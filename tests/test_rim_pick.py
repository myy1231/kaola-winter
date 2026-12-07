"""在实机相机标定下独立投影搭边方块，检查识别、精修与五轴抓放。"""
import json
import unittest
from contextlib import ExitStack, redirect_stdout
from io import StringIO
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from kaola_arm.geometry import joint_bounds, load_camera
from kaola_arm.feedback import refine_stage1_pick, verify_stage1_transfer
from kaola_arm.follower import execute
from kaola_arm.planning import make_plan
from kaola_arm.perception import check_observation_frame, detect_stage1_scene
from kaola_arm.wrist import camera_at


ROOT = Path(__file__).resolve().parents[1]
TABLE = -2.4
PINK = np.array([280., 0.])
ORANGE = np.array([280., -135.])
SQUARE = np.array([[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]])


def supported_block(direction, tilt, *, yaw=0., frame_yaw=0.):
    """底面最低点落桌，斜面经过粉框内沿上方 10 mm 的支撑点。"""
    slope_angle = np.deg2rad(tilt)
    radial = Rotation.from_euler("z", direction + frame_yaw, degrees=True).as_matrix()
    rotation = radial @ Rotation.from_euler("y", -tilt, degrees=True).as_matrix()
    rotation = rotation @ Rotation.from_euler("z", yaw, degrees=True).as_matrix()
    bottom = np.column_stack((SQUARE * 20, np.zeros(4))) @ rotation.T
    local_x = bottom @ radial[:, 0]
    origin = np.r_[PINK, TABLE - bottom[:, 2].min()]
    origin += radial[:, 0] * (50. - 10. / np.tan(slope_angle) - local_x.min())
    return bottom + origin, rotation


def scene_image(camera, bottom, rotation, *, uniform=False, frame_yaw=0., occlude=False):
    bg = (175, 190, 200)
    image = np.full((720, 1280, 3), bg, np.uint8)

    def project(points):
        return cv2.projectPoints(np.array(points, dtype=float), camera["rvec"], camera["t_mm"],
                                 np.array(camera["K"]), np.array(camera["dist"]))[0].reshape(-1, 2).round().astype(np.int32)

    axes = Rotation.from_euler("z", frame_yaw, degrees=True).as_matrix()[:2, :2]
    for center, color in [(PINK, (160, 100, 210)), (ORANGE, (60, 100, 195))]:
        for half, paint in [(60., color), (50., bg)]:
            boundary = np.column_stack((center + (SQUARE * half) @ axes.T, np.full(4, TABLE + 10.)))
            cv2.fillConvexPoly(image, project(boundary), paint)
    top = bottom + 40 * rotation[:, 2]
    hull = cv2.convexHull(project(np.vstack((top, bottom))))
    cv2.fillConvexPoly(image, hull, (140, 78, 15))
    if not uniform:
        cv2.fillConvexPoly(image, project(top), (205, 133, 32))
    if occlude:
        # 用射线与真实方块及四段框壁求交，按深度遮挡靠近相机的蓝色侧面。
        mask = np.zeros(image.shape[:2], np.uint8)
        cv2.fillConvexPoly(mask, hull, 1)
        v, u = np.nonzero(mask)
        pixels = np.column_stack((u, v)).astype(float)
        xy = cv2.undistortPoints(pixels[:, None], np.array(camera["K"]), np.array(camera["dist"])).reshape(-1, 2)
        camera_r = cv2.Rodrigues(camera["rvec"])[0]
        origin = -camera_r.T @ camera["t_mm"]
        rays = np.column_stack((xy, np.ones(len(u)))) @ camera_r

        def distance(center, basis, half):
            o, d = (origin - center) @ basis, rays @ basis
            with np.errstate(divide="ignore"):
                near, far = (-half - o) / d, (half - o) / d
            enter = np.minimum(near, far).max(axis=1)
            return np.where(enter <= np.maximum(near, far).min(axis=1), enter, np.inf)

        block_depth = distance((top + bottom).mean(axis=0) / 2, rotation, np.full(3, 20.))
        frame_basis = Rotation.from_euler("z", frame_yaw, degrees=True).as_matrix()
        for axis in (0, 1):
            half = np.array([60., 60., 5.])
            half[axis] = 5.
            for sign in (-1, 1):
                wall = np.r_[PINK, TABLE + 5.] + sign * 55 * frame_basis[:, axis]
                nearer = distance(wall, frame_basis, half) < block_depth
                image[v[nearer], u[nearer]] = (160, 100, 210)
    return image


class RimPickTests(unittest.TestCase):
    def setUp(self):
        path = ROOT / "config/local.json"
        self.cfg = json.loads(path.read_text())
        load_camera(self.cfg, path)
        self.home = np.array(self.cfg["home_deg"])
        self.cameras = [camera_at(self.cfg, self.home + [pan, 0, 0, 0, 0]) for pan in (0., 18.)]

    def measure(self, bottom, rotation, *, on_table=False, **options):
        images = [scene_image(cam, bottom, rotation, **options) for cam in self.cameras]
        return detect_stage1_scene(images[0], self.cfg, self.cameras[0],
                                   second_view=(images[1], self.cameras[1]), on_table=on_table)

    def test_recovers_different_rims_and_uniform_cube(self):
        for direction, tilt, yaw, frame_yaw, uniform in [(0, 15, 0, 0, False), (180, 18, 0, 0, False),
                                                          (90, 23, 15, 12, True), (-90, 17, 0, 0, True)]:
            with self.subTest(direction=direction):
                bottom, rotation = supported_block(direction, tilt, yaw=yaw, frame_yaw=frame_yaw)
                cube = self.measure(bottom, rotation, uniform=uniform, frame_yaw=frame_yaw)["blue_cube_3d"]
                np.testing.assert_allclose(cube["center_xyz_mm"], bottom.mean(axis=0) + 20 * rotation[:, 2], atol=2.5)
                self.assertAlmostEqual(cube["tilt_deg"], tilt, delta=3.)
                self.assertGreater(np.dot(cube["top_normal_base"], rotation[:, 2]), np.cos(np.deg2rad(4.)))
                cam = self.cameras[0]
                image = scene_image(cam, bottom, rotation, uniform=uniform, frame_yaw=frame_yaw)
                check_observation_frame(image, {}, self.cfg, cam, True, check_cube=True)

    def test_rim_occlusion_and_center_beyond_opening(self):
        for direction, offset in [(180, [0, 0, 0]), (-90, [0, 110, 0])]:
            bottom, rotation = supported_block(direction, 20)
            bottom += offset
            cube = self.measure(bottom, rotation, occlude=True)["blue_cube_3d"]
            np.testing.assert_allclose(cube["center_xyz_mm"], bottom.mean(axis=0) + 20 * rotation[:, 2], atol=3.)
            self.assertAlmostEqual(cube["tilt_deg"], 20., delta=3.)

    def test_flat_assertion_and_unrelated_tilt_rejected(self):
        bottom, rotation = supported_block(0, 18)
        with self.assertRaisesRegex(ValueError, "平放条件"):
            self.measure(bottom, rotation, on_table=True)
        from kaola_vision.cube_pose import check_source_region, cube_geometry
        outside = cube_geometry(bottom.mean(axis=0) + 20 * rotation[:, 2] + [100., 0., 0.], rotation, 40.)
        with self.assertRaisesRegex(ValueError, "顶沿"):
            check_source_region(outside, {"center_xy_mm": PINK, "angle_deg": 0}, self.cfg["stage1_task"], TABLE)

    def test_same_grasp_and_hover_planner_for_table_and_four_rims(self):
        for direction, angle in [(0, 0), (0, 18), (180, 16), (90, 20), (-90, 17)]:
            with self.subTest(direction=direction, angle=angle):
                if angle:
                    bottom, rotation = supported_block(direction, angle)
                else:
                    bottom = np.column_stack((PINK + SQUARE * 20, np.full(4, TABLE)))
                    rotation = np.eye(3)
                scene = self.measure(bottom, rotation)
                cube, pink, orange = (scene[k] for k in ("blue_cube_3d", "pink_frame_3d", "orange_frame_3d"))
                steps = make_plan(self.cfg, scene["centers"], [1280, 720], cube_pose_3d=cube,
                                  source_frame_3d=pink, target_frame_3d=orange)
                hover = next(s.joints for s in steps if s.waypoint == "pick_hover")
                image = scene_image(camera_at(self.cfg, hover), bottom, rotation)
                refined = refine_stage1_pick(self.cfg, hover, image, measured_cube=cube,
                                             source_frame=pink, target_frame=orange)
                self.assertIn("place_work", refined)
                np.testing.assert_allclose(refined["cube_3d"]["rotation_base_from_cube"], cube["rotation_base_from_cube"])
                np.testing.assert_allclose(refined["cube_3d"]["center_xyz_mm"],
                                           bottom.mean(axis=0) + rotation[:, 2] * 20, atol=3.)
        placed = np.column_stack((ORANGE + SQUARE * 20, np.full(4, TABLE)))
        self.assertTrue(verify_stage1_transfer(scene_image(self.cameras[0], placed, np.eye(3)),
                                               self.cfg, self.cameras[0])["passed"])
        straddling = scene_image(self.cameras[0], placed + [38., 0., 0.], np.eye(3))
        self.assertFalse(verify_stage1_transfer(straddling, self.cfg, self.cameras[0])["passed"])

    def test_closed_loop_carries_corrected_pose_into_transfer(self):
        bottom, rotation = supported_block(180, 16)
        scene = self.measure(bottom, rotation)
        cube, pink, orange = (scene[k] for k in ("blue_cube_3d", "pink_frame_3d", "orange_frame_3d"))
        steps = make_plan(self.cfg, scene["centers"], [1280, 720], cube_pose_3d=cube,
                          source_frame_3d=pink, target_frame_3d=orange)
        actual = np.r_[self.home, self.cfg["grip_open"]]
        visited = []

        def move(robot, step, *args, **kwargs):
            actual[:] = np.r_[step.joints, step.opening]
            visited.append(step)

        def capture(*args, **kwargs):
            camera = camera_at(self.cfg, actual[:5])
            if visited[-1].waypoint == "pick_hover":
                return {}, scene_image(camera, bottom + [1.5, 0., 0.], rotation)
            settled = np.column_stack((ORANGE + SQUARE * 20, np.full(4, TABLE)))
            return {}, scene_image(camera, settled, np.eye(3))

        with ExitStack() as stack:
            def replace(name, **kwargs):
                return stack.enter_context(patch("kaola_arm.follower." + name, **kwargs))
            replace("read_pose", side_effect=lambda robot: actual.copy())
            replace("start_position_control")
            replace("_check_servo_health")
            replace("_release_gripper_only")
            replace("move", side_effect=move)
            replace("stable_measurement", side_effect=capture)
            output = stack.enter_context(redirect_stdout(StringIO()))
            execute(object(), steps, self.cfg, scene["centers"], None, observation_joints=self.home,
                    bounds=joint_bounds(self.cfg), measured_cube=cube, source_frame=pink, target_frame=orange)
        self.assertIn("放置通过", output.getvalue())
        for name in ("pick_work", "place_work"):
            original = next(s.joints for s in steps if s.waypoint == name)
            corrected = next(s.joints for s in visited if s.waypoint == name)
            self.assertFalse(np.allclose(original, corrected))

    def test_moved_frame_wall_rejects_previously_clear_route(self):
        from kaola_arm.grasp_collision import GraspCollisionScene

        scene = self.measure(*supported_block(0, 18))
        cube, pink, orange = (scene[k] for k in ("blue_cube_3d", "pink_frame_3d", "orange_frame_3d"))
        steps = make_plan(self.cfg, scene["centers"], [1280, 720], cube_pose_3d=cube,
                          source_frame_3d=pink, target_frame_3d=orange)
        shifted = dict(orange, center_xy_mm=np.array(orange["center_xy_mm"]) + [55., 0.])
        obstacle = GraspCollisionScene(self.cfg, pink, shifted, cube["center_xyz_mm"], cube["rotation_base_from_cube"])
        with self.assertRaisesRegex(ValueError, "target_wall"):
            obstacle.validate(steps)
