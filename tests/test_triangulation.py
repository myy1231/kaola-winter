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
from kaola_arm.follower import capture_second_view, choose_second_view_joints
import run_pick_place
from kaola_arm.perception import detect_stage1_scene
from kaola_arm.planning import make_plan
from kaola_arm.wrist import camera_at
from kaola_vision.pipeline import analyze_frame
from kaola_vision.triangulation import full_cube_contour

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

    def test_uniform_lighting_and_three_face_shading_triangulation(self):
        """无明暗差漫射光与三面明暗变化下，双视角定位均应稳定收敛到毫米级。"""
        table_z = self.cfg["geometry"]["table_z_mm"]
        support = table_z + 20.0
        corners = np.array([[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]])

        def render(camera, yaw_deg, top_c, s1_c, s2_c, cube_xy=(312., 0.), pink_xy=(312., 0.), orange_xy=(310., -150.)):
            frame = np.full((720, 1280, 3), (175, 190, 200), np.uint8)

            def proj(pts):
                return cv2.projectPoints(
                    pts.astype(float), camera["rvec"], camera["t_mm"],
                    np.asarray(camera["K"]), np.asarray(camera["dist"]),
                )[0].reshape(-1, 2).round().astype(np.int32)

            for center, color in [(pink_xy, (160, 100, 210)), (orange_xy, (60, 100, 195))]:
                cv2.fillConvexPoly(frame, proj(np.column_stack((np.asarray(center) + corners * 60., np.full(4, 2.6)))), color)
                cv2.fillConvexPoly(frame, proj(np.column_stack((np.asarray(center) + corners * 50., np.full(4, 2.6)))), (175, 190, 200))
            y = np.deg2rad(yaw_deg)
            xy = (corners * 20.) @ np.array([[np.cos(y), np.sin(y)], [-np.sin(y), np.cos(y)]]) + np.asarray(cube_xy)
            top3 = np.column_stack((xy, np.full(4, support + 40.)))
            bot3 = np.column_stack((xy, np.full(4, support)))
            R_cb = cv2.Rodrigues(np.asarray(camera["rvec"], float))[0]
            cam_origin = -R_cb.T @ np.asarray(camera["t_mm"], float).reshape(3)
            for i, sc in enumerate((s1_c, s2_c, s1_c, s2_c)):
                j = (i + 1) % 4
                face = np.array([bot3[i], bot3[j], top3[j], top3[i]])
                if np.cross(face[1] - face[0], face[3] - face[0]) @ (cam_origin - face.mean(axis=0)) > 0:
                    cv2.fillConvexPoly(frame, proj(face), sc)
            cv2.fillConvexPoly(frame, proj(top3), top_c)
            return frame

        # 1) 完全均匀漫射光（顶面与侧面同色，Otsu 无法分割顶面 → 走三维轮廓回退）。
        f1 = render(self.cameras[0], 27., (205, 133, 32), (205, 133, 32), (205, 133, 32))
        f2 = render(self.cameras[1], 27., (205, 133, 32), (205, 133, 32), (205, 133, 32))
        cube = detect_stage1_scene(f1, self.cfg, self.cameras[0], second_view=(f2, self.cameras[1]))["blue_cube_3d"]
        np.testing.assert_allclose(cube["center_xyz_mm"], [312., 0., support + 20.], atol=2.5)
        self.assertAlmostEqual(cube["yaw_deg"], 27., delta=3.)
        self.assertEqual(cube["method"], "silhouette")

        # 2) 三面明暗不同且位于此前 Otsu 易失配的偏航角（60°–85°）。
        for yaw in (60., 70., 80.):
            g1 = render(self.cameras[0], yaw, (205, 133, 32), (140, 78, 15), (175, 105, 22))
            g2 = render(self.cameras[1], yaw, (205, 133, 32), (140, 78, 15), (175, 105, 22))
            res = detect_stage1_scene(g1, self.cfg, self.cameras[0], second_view=(g2, self.cameras[1]))["blue_cube_3d"]
            np.testing.assert_allclose(res["center_xyz_mm"], [312., 0., support + 20.], atol=2.5)

    def test_raised_cube_near_pink_wall_and_adaptive_second_pan(self):
        """贴近粉框内壁的垫高蓝块与左侧（+Y）摆放的粉框都应自动居中拍摄并准确重建。"""
        table_z = self.cfg["geometry"]["table_z_mm"]
        bounds = joint_bounds(self.cfg)
        corners = np.array([[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]])

        def render_at(camera, pink_xy, cube_xy, orange_xy, support_z, yaw_deg=15.):
            frame = np.full((720, 1280, 3), (175, 190, 200), np.uint8)

            def proj(pts):
                return cv2.projectPoints(
                    pts.astype(float), camera["rvec"], camera["t_mm"],
                    np.asarray(camera["K"]), np.asarray(camera["dist"]),
                )[0].reshape(-1, 2).round().astype(np.int32)

            for center, color in [(pink_xy, (160, 100, 210)), (orange_xy, (60, 100, 195))]:
                cv2.fillConvexPoly(frame, proj(np.column_stack((np.asarray(center) + corners * 60., np.full(4, 2.6)))), color)
                cv2.fillConvexPoly(frame, proj(np.column_stack((np.asarray(center) + corners * 50., np.full(4, 2.6)))), (175, 190, 200))
            y = np.deg2rad(yaw_deg)
            xy = (corners * 20.) @ np.array([[np.cos(y), np.sin(y)], [-np.sin(y), np.cos(y)]]) + np.asarray(cube_xy)
            top = proj(np.column_stack((xy, np.full(4, support_z + 40.))))
            bot = proj(np.column_stack((xy, np.full(4, support_z))))
            cv2.fillConvexPoly(frame, cv2.convexHull(np.vstack((bot, top))), (140, 78, 15))
            cv2.fillConvexPoly(frame, top, (205, 133, 32))
            # 画面底部加入同色蓝色夹爪，确认回退逻辑绝不误检夹爪。
            cv2.rectangle(frame, (300, 560), (460, 719), (200, 140, 20), -1)
            return frame

        # 1) 粉框在左侧 +Y=100 mm，自适应第二视角应自动选 -18° 而非 +18°（避免左边缘裁切）。
        f1_left = render_at(self.cameras[0], (300., 100.), (300., 100.), (310., -150.), table_z + 20.)
        _, _, r1_left = analyze_frame(f1_left, self.cfg["vision"], colors=("pink", "blue"))
        q2_left = choose_second_view_joints(self.cfg, self.home, bounds, target_uv=r1_left["blue"].center)
        self.assertAlmostEqual(q2_left[0] - self.home[0], -18.0)
        cam2_left = camera_at(self.cfg, q2_left)
        f2_left = render_at(cam2_left, (300., 100.), (300., 100.), (310., -150.), table_z + 20.)
        cube_left = detect_stage1_scene(f1_left, self.cfg, self.cameras[0], second_view=(f2_left, cam2_left))["blue_cube_3d"]
        np.testing.assert_allclose(cube_left["center_xyz_mm"], [300., 100., table_z + 40.], atol=2.5)

        # 2) 垫高 40 mm 且贴近粉框侧壁（offset=(0, ±25 mm)），2D 投影部分越过粉框边壁时仍应准确重建。
        for dy in (25.0, -25.0):
            cxy = (312., dy)
            a_img = render_at(self.cameras[0], (312., 0.), cxy, (310., -150.), table_z + 40.)
            b_img = render_at(self.cameras[1], (312., 0.), cxy, (310., -150.), table_z + 40.)
            cube_edge = detect_stage1_scene(a_img, self.cfg, self.cameras[0], second_view=(b_img, self.cameras[1]))["blue_cube_3d"]
            np.testing.assert_allclose(cube_edge["center_xyz_mm"], [312., dy, table_z + 60.], atol=2.5)

    def test_full_cube_contour_handles_concave_seed_and_hover_clamps_negative_support(self):
        """非凸种子轮廓（质心在轮廓外）仍可找回完整蓝块；悬停精修对小幅负支撑高误差应钳位到桌面。"""
        frame = np.full((720, 1280, 3), (175, 190, 200), np.uint8)
        cv2.rectangle(frame, (500, 200), (620, 320), (205, 133, 32), -1)
        # 构造一个 C 形非凸种子，使其质心落在轮廓外部但本身与蓝块重叠。
        concave_seed = np.array([
            [505, 205], [615, 205], [615, 220], [520, 220],
            [520, 300], [615, 300], [615, 315], [505, 315],
        ], dtype=np.int32)
        recovered = full_cube_contour(frame, concave_seed, self.cfg["vision"])
        self.assertGreater(cv2.contourArea(recovered), 13000)

        # 悬停精修遇到略低于桌面的小幅负支撑面估计时，传给 3D 拟合的高度应钳位至 table_z_mm。
        table_z = self.cfg["geometry"]["table_z_mm"]
        hover_img = raised_scene(self.cameras[1], table_z, 40., 20.)
        slightly_low_cube = {"center_xy_mm": [312., 0.], "yaw_deg": 20., "support_z_mm": table_z - 1.5}
        with patch("kaola_vision.pipeline.fit_cube_pose_3d", return_value={"center_xy_mm": [312., 0.], "yaw_deg": 20., "iou": 0.95}) as fit:
            refine_stage1_pick(self.cfg, self.second, hover_img, measured_cube=slightly_low_cube)
        self.assertEqual(fit.call_args.args[2], table_z)


if __name__ == "__main__":
    unittest.main()
