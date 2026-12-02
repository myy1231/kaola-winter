"""双视角真实帧、已知抬高量及退化观测回归。"""
from contextlib import ExitStack, nullcontext, redirect_stdout
from io import StringIO
import json
import sys
from pathlib import Path
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from kaola_arm.feedback import refine_stage1_pick
from kaola_arm.geometry import forward, joint_bounds, load_camera, model_mapping
from kaola_arm.follower import capture_second_view
import run_pick_place
from kaola_arm.perception import detect_stage1_scene
from kaola_arm.planning import make_plan
from kaola_arm.wrist import camera_at

ROOT = Path(__file__).resolve().parents[1]


def raised_scene(camera, support_z, edge, yaw_deg):
    """以已知基座几何独立投影场景，用于验证从两帧还原未知支撑面。"""
    frame = np.full((720, 1280, 3), (175, 190, 200), np.uint8)
    corners = np.array([[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]])

    def project(xy, z):
        points = np.column_stack((xy, np.full(4, z)))
        pixels = cv2.projectPoints(points, camera["rvec"], camera["t_mm"],
                                   np.asarray(camera["K"]), np.asarray(camera["dist"]))[0]
        return pixels.reshape(-1, 2).round().astype(np.int32)

    for center, color in [([312., 0.], (160, 100, 210)), ([310., -150.], (60, 100, 195))]:
        cv2.fillConvexPoly(frame, project(center + corners * 60., 2.6), color)
        cv2.fillConvexPoly(frame, project(center + corners * 50., 2.6), (175, 190, 200))
    y = np.deg2rad(yaw_deg)
    edges = (corners * (edge / 2)) @ np.array([[np.cos(y), np.sin(y)], [-np.sin(y), np.cos(y)]])
    xy = edges + [312., 0.]
    top = project(xy, support_z + edge)
    hull = cv2.convexHull(np.vstack((project(xy, support_z), top)))
    cv2.fillConvexPoly(frame, hull, (140, 78, 15))
    cv2.fillConvexPoly(frame, top, (205, 133, 32))
    return frame


class TriangulationTests(unittest.TestCase):
    def setUp(self):
        path = ROOT / "config/local.json"
        self.cfg = json.loads(path.read_text())
        load_camera(self.cfg, path)
        self.home = np.array(self.cfg["home_deg"])
        self.second = self.home.copy()
        self.second[0] += self.cfg["stage1_task"]["second_view_pan_offset_deg"]
        self.cameras = [camera_at(self.cfg, q) for q in [self.home, self.second]]

    def test_recorded_pair(self):
        directory = ROOT / "outputs/stage1-pick-place"
        first = cv2.imread(str(directory / "00_observe.png"))
        second = cv2.imread(str(directory / "01_pick_hover.png"))
        if first is None or second is None:
            self.skipTest("缺少归档实拍样本")
        a = camera_at(self.cfg, [-6.20, -52.53, 31.74, 85.67, -90.71])
        b = camera_at(self.cfg, [-7.65, -0.40, -0.44, 72.83, -95.15])
        cube = detect_stage1_scene(first, self.cfg, a, second_view=(second, b))["blue_cube_3d"]
        np.testing.assert_allclose(cube["center_xyz_mm"], [312.5, -6.8, 17.6], atol=3.)
        self.assertLess(cube["max_reprojection_error_px"], 4.)

    def test_raised_cube_and_grasp_height(self):
        support = self.cfg["geometry"]["table_z_mm"] + 20.
        first, second = [raised_scene(cam, support, 40., 27.) for cam in self.cameras]
        scene = detect_stage1_scene(first, self.cfg, self.cameras[0], second_view=(second, self.cameras[1]))
        cube = scene["blue_cube_3d"]
        np.testing.assert_allclose(cube["center_xyz_mm"], [312., 0., support + 20.], atol=2.)
        self.assertAlmostEqual(cube["yaw_deg"], 27., delta=3.)
        steps = make_plan(self.cfg, scene["centers"], [1280, 720], cube_pose_3d=cube,
                          target_frame_3d=scene["orange_frame_3d"])
        g = self.cfg["geometry"]
        sign, offset = model_mapping(g)
        tcp = np.array(g["tcp_offset_mm"])
        open_tcp = tcp + self.cfg["gripper_ticks"]["open_tcp_offset_delta_mm"]
        for waypoint, expected_z, effector in [
            ("pick_work", support + 19., open_tcp), ("pick_lift", support + 95., tcp),
            ("place_work", g["place"]["work_z_mm"], tcp),
        ]:
            step = next(s for s in steps if s.waypoint == waypoint)
            self.assertAlmostEqual(forward(step.joints * sign + offset, effector)[2, 3], expected_z, delta=2.)
        # 近景精修沿用测得的支撑高度；检查传给模型拟合和 IK 的实际参数。
        with patch("kaola_vision.pipeline.fit_cube_pose_3d", return_value=cube) as fit:
            refined = refine_stage1_pick(self.cfg, self.second, second, measured_cube=cube)
        self.assertEqual(fit.call_args.args[2], cube["support_z_mm"])
        self.assertAlmostEqual(forward(refined["pick_work"] * sign + offset, open_tcp)[2, 3],
                               support + 19., delta=2.)

    def test_second_capture_uses_actual_pose_and_returns(self):
        # 第二视角实测关节和命令相差 1°，三角测量必须使用实测位姿。
        actual = self.second.copy()
        actual[0] -= 1.
        readings = [np.r_[q, 45.] for q in (self.home, actual, actual, self.home)]
        frame = raised_scene(camera_at(self.cfg, actual), 0., 40., 15.)
        with ExitStack() as stack:
            def mock_call(name, **kwargs):
                return stack.enter_context(patch("kaola_arm.follower." + name, **kwargs))
            mock_call("start_position_control")
            move = mock_call("move")
            mock_call("check_servo_health")
            mock_call("read_pose", side_effect=readings)
            mock_call("capture_scene", return_value=({}, frame))
            release = mock_call("_release_gripper_only")
            returned, cam = capture_second_view(object(), object(), self.cfg, self.home, joint_bounds(self.cfg))
        self.assertIs(returned, frame)
        np.testing.assert_allclose(cam["t_mm"], camera_at(self.cfg, actual)["t_mm"])
        np.testing.assert_allclose(move.call_args_list[0].args[1].joints, self.second)
        np.testing.assert_allclose(move.call_args_list[1].args[1].joints, self.home)
        release.assert_called_once()

    def test_live_entry_measures_before_grasp_even_in_open_loop(self):
        frames = [raised_scene(cam, 17.6, 40., 27.) for cam in self.cameras]
        for command in (["measure"], ["run"], ["run", "--open-loop"]):
            with self.subTest(command=command), ExitStack() as stack:
                stack.enter_context(patch.object(sys, "argv", ["run_pick_place", *command]))
                stack.enter_context(redirect_stdout(StringIO()))
                def mock_call(name, **kwargs):
                    return stack.enter_context(patch.object(run_pick_place, name, **kwargs))
                mock_call("camera_session", return_value=nullcontext(object()))
                mock_call("session", return_value=nullcontext(object()))
                mock_call("read_pose", return_value=np.r_[self.home, 45.])
                mock_call("capture_scene", return_value=({}, frames[0]))
                mock_call("read_joint_bounds", return_value=None)
                acquisition = mock_call("capture_second_view", return_value=(frames[1], self.cameras[1]))
                execute = mock_call("execute")
                run_pick_place.main()
                acquisition.assert_called_once()
                if command == ["measure"]:
                    execute.assert_not_called()
                else:
                    self.assertAlmostEqual(execute.call_args.kwargs["measured_cube"]["support_z_mm"], 17.6, delta=2.)
                    self.assertEqual(execute.call_args.kwargs["feedback"], "--open-loop" not in command)

    def test_coincident_views_rejected(self):
        first = raised_scene(self.cameras[0], 0., 40., 15.)
        with self.assertRaisesRegex(ValueError, "三角测量失败"):
            detect_stage1_scene(first, self.cfg, self.cameras[0], second_view=(first, self.cameras[0]))


if __name__ == "__main__":
    unittest.main()
