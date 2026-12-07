"""用模拟舵机和随位姿变化的相机画面验证四个观察位。"""

import json
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from kaola_arm.follower import (
    capture_second_view, choose_second_view_joints, execute, read_joint_bounds, search_observation,
)
from kaola_arm.geometry import joint_bounds, load_camera
from kaola_arm.observation import choose_recovery_joints, frame_recovery_targets
from kaola_arm.perception import SceneNotFound, check_cube_view, detect
from kaola_arm.planning import Step
from kaola_arm.wrist import camera_at
from kaola_vision.pink_reference import rim_points
from kaola_vision.pipeline import analyze_frame
from test_pick_place import SimFollower
from test_triangulation import raised_scene


class ObservationSearchTest(unittest.TestCase):
    def setUp(self):
        path = Path(__file__).resolve().parents[1] / "config/local.json"
        self.cfg = json.loads(path.read_text())
        load_camera(self.cfg, path)
        self.cfg["image_size"] = [320, 240]
        home = np.array(self.cfg["home_deg"])
        self.views = [home] + [home + delta for delta in self.cfg["stage1_task"]["observation_offsets_deg"]]
        self.robot = SimFollower(object_present=False)
        calibration = json.loads((path.parent / "lerobot-calibration/so101_follower.json").read_text())
        for name, limits in self.robot.bus.calibration.items():
            limits.range_min = calibration[name]["range_min"]
            limits.range_max = calibration[name]["range_max"]
        self.robot.state = np.r_[self.cfg["park_deg"], self.cfg["park_gripper"]]
        self.robot.bus.read.return_value = 0  # 六个电机刚通电，尚未使能力矩。
        self.hardware = read_joint_bounds(self.robot)
        self.bounds = joint_bounds(self.cfg, self.hardware)
        self.camera = Mock()
        self.camera.get.return_value = 1
        self.visited = []

    def read_at_view(self, success_index):
        frame = np.full((240, 320, 3), 180, np.uint8)
        view = next(i for i, q in enumerate(self.views) if np.max(np.abs(self.robot.state[:5] - q)) < 1.)
        if not self.visited or self.visited[-1] != view:
            self.visited.append(view)
        # 第三位有两个色块，但橙框只露出很窄的一条。成功位没有蓝块也应结束搜索。
        if view in (0, 2) or view == success_index:
            cv2.rectangle(frame, (20, 55), (125, 160), (160, 100, 210), 9)
        if view in (1, 2) or view == success_index:
            right = 335 if view == 2 and view != success_index else 285
            left = 300 if right > 320 else 200
            cv2.rectangle(frame, (left, 65), (right, 170), (60, 100, 195), 9)
        return True, frame

    def search(self):
        with patch("kaola_arm.follower.time.sleep"):
            return search_observation(self.robot, self.camera, self.cfg, self.bounds, self.hardware)

    def test_from_folded_park_through_first_success_or_four_misses(self):
        for success in (0, 1, 2, 3, None):
            with self.subTest(success=success):
                # 卸力落稳后的实测起点，底座与名义停靠位有偏差。
                self.robot.state = np.array([0.132, -107.209, 94.857, 82.154, -89.978, 5.08])
                self.visited.clear()
                self.camera.read.side_effect = lambda: self.read_at_view(success)
                if success is None:
                    with self.assertRaisesRegex(SceneNotFound, "not found"):
                        self.search()
                    last = 3
                else:
                    centers, frame, pose = self.search()
                    self.assertEqual(set(centers), {"pink", "orange"})
                    self.assertEqual(frame.shape, (240, 320, 3))
                    np.testing.assert_allclose(pose, self.robot.state)
                    last = success
                self.assertEqual(self.visited, list(range(last + 1)))
                np.testing.assert_allclose(self.robot.state, np.r_[self.views[last], self.cfg["park_gripper"]], atol=.15)

    def test_lifts_from_measured_reset_rest(self):
        for rest_pose in (
            np.array([-9.714, -106.505, 96.791, 74.418, -90.857, .792]),
            np.array([-15.429, -109.407, 95.912, 80.132, -90.505, 1.91]),
        ):
            with self.subTest(rest_pose=rest_pose.tolist()):
                self.robot.state = rest_pose.copy()
                self.visited.clear()
                self.camera.read.side_effect = lambda: self.read_at_view(0)
                self.search()
                self.assertEqual(self.visited, [0])
                np.testing.assert_allclose(self.robot.state[:5], self.views[0], atol=.15)

    def test_rejects_unrecognized_rest_and_eeprom_overtravel_before_enabling_torque(self):
        for elbow, wrist in ((96.791, 55.), (97.6, 74.418)):
            with self.subTest(elbow=elbow, wrist=wrist):
                self.robot.state = np.array([-9.714, -106.505, elbow, wrist, -90.857, .792])
                with self.assertRaises(ValueError):
                    self.search()
                self.robot.bus.enable_torque.assert_not_called()
                self.robot.bus.sync_write.assert_not_called()

    def test_search_moves_to_a_new_view_after_last_view_is_cropped(self):
        self.cfg["image_size"] = [1280, 720]

        def render():
            q = self.robot.state[:5].copy()
            if not self.visited or np.max(np.abs(self.visited[-1] - q)) > 1.:
                self.visited.append(q)
            if any(np.max(np.abs(view - q)) < 1. for view in self.views[:3]):
                return True, np.full((720, 1280, 3), 180, np.uint8)
            return True, raised_scene(camera_at(self.cfg, q), -2.4, 40., 17.,
                                      pink_center=(310., 55.), orange_center=(310., 205.))

        self.camera.read.side_effect = render
        centers, frame, observed = self.search()
        np.testing.assert_allclose(self.visited[:4], self.views, atol=.15)
        self.assertEqual(len(self.visited), 5)
        self.assertEqual(set(centers), {"pink", "orange"})
        np.testing.assert_allclose(observed, self.robot.state)
        self.assertEqual(set(detect(frame, self.cfg["vision"], ("pink", "orange"))), set(centers))

    def test_search_recaptures_a_clipped_cube_before_accepting_first_view(self):
        self.cfg["image_size"] = [1280, 720]

        def render(q):
            return raised_scene(camera_at(self.cfg, q), 40., 40., 17., pink_center=(340., 70.))

        home = self.views[0]
        image = render(home)
        _, masks, results = analyze_frame(image, self.cfg["vision"], colors=("pink", "blue"))
        with self.assertRaisesRegex(SceneNotFound, "蓝块轮廓被画面截断"):
            check_cube_view(image, results, masks["pink"], self.cfg, camera_at(self.cfg, home))

        def read():
            q = self.robot.state[:5].copy()
            if not self.visited or np.max(np.abs(q - self.visited[-1])) > 1.:
                self.visited.append(q)
            return True, render(q)

        self.camera.read.side_effect = read
        with patch("kaola_arm.follower.time.sleep"):
            centers, image, observed = search_observation(
                self.robot, self.camera, self.cfg, self.bounds, self.hardware, check_cube=True, check_rim=True,
            )
        self.assertIn("blue", centers)
        self.assertGreaterEqual(len(self.visited), 2)
        self.assertLessEqual(len(self.visited), 4)
        np.testing.assert_allclose(observed[:5], self.visited[-1])
        np.testing.assert_array_equal(image, render(observed[:5]))

    def test_second_view_recaptures_touching_blue_with_kinematic_reference(self):
        self.cfg["image_size"] = [1280, 720]
        first = self.views[0]
        self.robot.state = np.r_[first, 45.]
        initial = raised_scene(camera_at(self.cfg, first), -2.4, 40., 17.)
        blue = detect(initial, self.cfg["vision"], ("blue",))["blue"]
        rejected = choose_second_view_joints(self.cfg, first, self.bounds, target_uv=blue)

        def read():
            q = self.robot.state[:5].copy()
            if not self.visited or np.max(np.abs(q - self.visited[-1])) > 1.:
                self.visited.append(q)
            frame = raised_scene(camera_at(self.cfg, q), -2.4, 40., 17.)
            if np.max(np.abs(q - rejected)) < 1.:
                # 粉框仍可辨认，蓝块的连通域单独触及图像上沿。
                u, v = np.rint(detect(frame, self.cfg["vision"], ("blue",))["blue"]).astype(int)
                cv2.line(frame, (u, v), (u, 0), (140, 78, 15), 10)
            return True, frame

        self.camera.read.side_effect = read
        with patch("kaola_arm.follower.time.sleep"):
            _, camera = capture_second_view(self.robot, self.camera, self.cfg, first, self.bounds, target_uv=blue)
        self.assertGreaterEqual(len(self.visited), 2)
        np.testing.assert_allclose(self.visited[0], rejected, atol=.15)
        np.testing.assert_allclose(camera["observed_joints_deg"], self.visited[-1])
        np.testing.assert_allclose(self.robot.state[:5], first, atol=.15)

    def test_visible_pink_corners_do_not_hide_a_missing_side(self):
        self.cfg["image_size"] = [1280, 720]
        camera = camera_at(self.cfg, self.views[0])
        image = raised_scene(camera, -2.4, 40., 17.)
        _, masks, results = analyze_frame(image, self.cfg["vision"], colors=("pink", "blue"))
        quad = cv2.approxPolyDP(results["pink"].contour, 8., True).reshape(-1, 2)
        a, b = quad[:2]
        start, end = np.rint([.88 * a + .12 * b, .12 * a + .88 * b]).astype(int)
        cv2.line(image, start, end, (175, 190, 200), 45)
        _, masks, results = analyze_frame(image, self.cfg["vision"], colors=("pink", "blue"))
        self.assertIsNotNone(results["pink"].center)
        with self.assertRaisesRegex(SceneNotFound, "粉框外边缺少可见边段"):
            check_cube_view(image, results, masks["pink"], self.cfg, camera)

    def test_second_view_retries_missing_rim_and_returns_to_first_pose(self):
        self.cfg["image_size"] = [1280, 720]
        first = self.views[0]
        self.robot.state = np.r_[first, 45.]
        task = self.cfg["stage1_task"]
        table_z = self.cfg["geometry"]["table_z_mm"]
        world = rim_points({"center_xy_mm": [312., 0.], "angle_deg": 0.}, task, table_z)
        initial = raised_scene(camera_at(self.cfg, first), table_z, 40., 17.)
        blue = detect(initial, self.cfg["vision"], ("blue",))["blue"]
        rejected = choose_second_view_joints(self.cfg, first, self.bounds, target_uv=blue, rim=world)

        def render():
            q = self.robot.state[:5].copy()
            if not self.visited or np.max(np.abs(self.visited[-1] - q)) > 1.:
                self.visited.append(q)
            frame = raised_scene(camera_at(self.cfg, q), table_z, 40., 17.)
            if np.max(np.abs(rejected - q)) < 1.:
                frame[(frame == [160, 100, 210]).all(axis=2)] = [175, 190, 200]
            return True, frame

        self.camera.read.side_effect = render
        with patch("kaola_arm.follower.time.sleep"):
            frame, camera = capture_second_view(self.robot, self.camera, self.cfg, first, self.bounds,
                                                target_uv=blue, rim=world)
        self.assertEqual(len(self.visited), 2)
        np.testing.assert_allclose(self.visited[0], rejected, atol=.15)
        np.testing.assert_allclose(camera["observed_joints_deg"], self.visited[1])
        self.assertEqual(set(detect(frame, self.cfg["vision"], ("pink", "blue"))), {"pink", "blue"})
        np.testing.assert_allclose(self.robot.state[:5], first, atol=.15)

    def test_reconstruction_can_request_another_second_view(self):
        self.cfg["image_size"] = [1280, 720]
        first = self.views[0]
        self.robot.state = np.r_[first, 45.]
        table = self.cfg["geometry"]["table_z_mm"]
        self.camera.read.side_effect = lambda: (True, raised_scene(camera_at(self.cfg, self.robot.state[:5]),
                                                                  table, 40., 17.))
        first_image = self.camera.read()[1]
        target = detect(first_image, self.cfg["vision"], ("blue",))["blue"]
        positions = []

        def validate(pair):
            positions.append(pair[1]["observed_joints_deg"])
            if len(positions) == 1:
                raise SceneNotFound("角点对应不唯一", color="blue", frame=pair[0])

        with patch("kaola_arm.follower.time.sleep"):
            capture_second_view(self.robot, self.camera, self.cfg, first, self.bounds,
                                target_uv=target, validate_pair=validate)
        self.assertEqual(len(positions), 2)
        self.assertFalse(np.allclose(*positions, atol=1.))
        np.testing.assert_allclose(self.robot.state[:5], first, atol=.15)

    def test_post_release_rechecks_from_new_view_and_returns(self):
        self.cfg["image_size"] = [1280, 720]
        first = self.views[-1]
        self.robot.state = np.r_[first, 45.]
        frame = raised_scene(camera_at(self.cfg, first), -2.4, 40., 17.,
                             pink_center=(310., 55.), orange_center=(310., 205.))
        steps = [Step("释放", first, 45.), Step("返回起点", first, 45.)]
        reports = [{"passed": False, "reason": "橙框被裁切", "frame_edges_missing": "orange"},
                   {"passed": True, "placement_offset_mm": 1.}]
        with patch("kaola_arm.follower.time.sleep"), \
             patch("kaola_arm.follower.stable_measurement", return_value=([0.], frame)), \
             patch("kaola_arm.follower.verify_stage1_transfer", side_effect=reports) as verify:
            execute(self.robot, steps, self.cfg, {}, None, cam=self.camera, bounds=self.bounds,
                    observation_joints=first)
        self.assertEqual(verify.call_count, 2)
        cameras = [call.args[2] for call in verify.call_args_list]
        self.assertGreater(np.linalg.norm(cameras[0]["t_mm"] - cameras[1]["t_mm"]), 5.)
        np.testing.assert_allclose(self.robot.state[:5], first, atol=.15)

    def test_recovery_rejects_candidate_paths_that_fail_validation(self):
        self.cfg["image_size"] = [1280, 720]
        q = self.views[-1]
        frame = raised_scene(camera_at(self.cfg, q), -2.4, 40., 17.,
                             pink_center=(310., 55.), orange_center=(310., 205.))
        targets = frame_recovery_targets(frame, self.cfg, q, "orange", ("pink", "orange"))
        with patch("kaola_arm.observation.validate_path", side_effect=ValueError("净空不足")) as validate:
            self.assertIsNone(choose_recovery_joints(self.cfg, q, self.bounds, targets, self.views))
        validate.assert_called()

    def test_acquisition_fault_is_not_a_search_miss(self):
        self.camera.read.return_value = (False, None)
        with self.assertRaisesRegex(RuntimeError, "读帧失败"):
            self.search()
        np.testing.assert_allclose(self.robot.state[:5], self.views[0], atol=.15)
        self.camera.read.assert_called_once()

    def test_out_of_bounds_start_away_from_park_rejected_before_motion(self):
        self.robot.state[4] += 30
        with self.assertRaisesRegex(ValueError, "停靠位抬升路径"):
            self.search()
        self.robot.bus.sync_write.assert_not_called()
        self.robot.bus.enable_torque.assert_not_called()
