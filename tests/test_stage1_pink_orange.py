"""第一阶段“粉色框内蓝块 → 橙色框”核心算法单元测试与实拍回归测试。"""

import json
from pathlib import Path
import unittest

import cv2
import numpy as np

from kaola_arm.feedback import refine_stage1_pick, verify_stage1_transfer
from kaola_arm.geometry import joint_bounds, load_camera
from kaola_arm.perception import detect_stage1_scene
from kaola_arm.planning import make_plan
from kaola_arm.wrist import camera_at
from kaola_vision.pipeline import analyze_frame

ROOT = Path(__file__).resolve().parents[1]


class Stage1PinkOrangeTest(unittest.TestCase):
    def setUp(self):
        self.cfg_path = ROOT / "config" / "local.json"
        self.cfg = json.loads(self.cfg_path.read_text(encoding="utf-8"))
        load_camera(self.cfg, self.cfg_path)
        self.obs_joints = np.array([-6.20, -52.53, 31.74, 85.67, -90.71])
        self.hover_joints = np.array([-7.65, -0.40, -0.44, 72.83, -95.15])

    def test_blue_jaw_outside_pink_frame_is_ignored(self):
        """即使画面底部存在大片同色蓝色机械臂夹爪，也只识别粉色框内部的蓝块。"""
        frame = np.full((720, 1280, 3), (175, 190, 200), np.uint8)
        # 在画面上方绘制粉色空心框（BGR ≈ 160, 100, 210 → HSV H≈165）
        cv2.rectangle(frame, (420, 80), (740, 400), (160, 100, 210), 22)
        # 在粉色框内部绘制蓝色物块（BGR ≈ 200, 140, 20 → HSV H≈102）
        cv2.rectangle(frame, (540, 180), (650, 290), (200, 140, 20), -1)
        # 在画面右侧绘制橙色空心框（BGR ≈ 60, 100, 195 → HSV H≈9）
        cv2.rectangle(frame, (860, 110), (1180, 430), (60, 100, 195), 22)
        # 在画面底部绘制两根巨大的同色蓝色夹爪（位于粉色框外部）
        cv2.rectangle(frame, (280, 500), (460, 719), (200, 140, 20), -1)
        cv2.rectangle(frame, (820, 500), (1000, 719), (200, 140, 20), -1)

        _, _, results = analyze_frame(frame, self.cfg["vision"])
        self.assertIsNotNone(results["pink"].center)
        self.assertIsNotNone(results["orange"].center)
        self.assertIsNotNone(results["blue"].center)
        # 蓝块中心应落在粉色框内部（约 595, 235），绝不会受到底部蓝色夹爪干扰。
        np.testing.assert_allclose(results["blue"].center, (595.0, 235.0), atol=5.0)

    def test_fixed_jaw_intruding_into_pink_frame_and_touching_cube_is_excluded(self):
        """固定夹指尖端伸入粉色框并与蓝块粘连时，排除多边形应隔离夹指并保持 3D 精修无偏。"""
        from kaola_vision.hsv_segmentation import color_exclusion_mask
        from kaola_vision.pipeline import fit_cube_pose_3d
        from kaola_vision.triangulation import full_cube_contour

        # 1) 构造与实拍悬停图一致的场景：蓝色固定夹指尖端伸入粉框并与蓝块左下角直接粘连。
        frame = np.full((720, 1280, 3), (175, 190, 200), np.uint8)
        cv2.rectangle(frame, (440, 250), (880, 620), (160, 100, 210), 26)
        cv2.rectangle(frame, (586, 360), (754, 528), (210, 160, 40), -1)
        jaw = np.array([[586, 482], [566, 480], [312, 719], [538, 719], [588, 540]], np.int32)
        cv2.fillPoly(frame, [jaw], (155, 105, 25))

        # 未配置排除多边形时，复现夹指与蓝块粘连导致矩形度不足、候选为 0 的问题。
        no_excl_vision = json.loads(json.dumps(self.cfg["vision"]))
        no_excl_vision["blue"].pop("exclude_polygons", None)
        no_excl_vision["blue"].pop("exclude_image_size", None)
        _, _, bad_results = analyze_frame(frame, no_excl_vision, colors=("pink", "blue"))
        self.assertEqual(bad_results["blue"].candidate_count, 0)

        # 启用 local.json 中的固定夹指排除多边形后，检测与 full_cube_contour 均能准确找回蓝块。
        _, _, ok_results = analyze_frame(frame, self.cfg["vision"], colors=("pink", "blue"))
        self.assertEqual(ok_results["blue"].candidate_count, 1)
        np.testing.assert_allclose(ok_results["blue"].center, (670.0, 444.0), atol=6.0)
        recovered = full_cube_contour(frame, ok_results["blue"].contour, self.cfg["vision"])
        self.assertGreater(cv2.contourArea(recovered), 25000.0)

        # 2) 验证遮挡感知 3D 拟合：即使夹指遮挡蓝块左下角 35 px，传入 valid_mask 后仍无偏收敛。
        cam_hover = camera_at(self.cfg, self.hover_joints)
        table_z = float(self.cfg["geometry"]["table_z_mm"])
        half = 20.0
        true_cx, true_cy, true_yaw = 312.0, -6.0, 20.0
        rad = np.deg2rad(true_yaw)
        rot = np.array([[np.cos(rad), -np.sin(rad)], [np.sin(rad), np.cos(rad)]])
        sq = (np.array([[-half, -half], [half, -half], [half, half], [-half, half]]) @ rot.T) + [true_cx, true_cy]
        pts3 = np.vstack((np.column_stack((sq, np.full(4, table_z + 40.0))),
                          np.column_stack((sq, np.full(4, table_z)))))
        proj = cv2.projectPoints(pts3, cam_hover["rvec"], cam_hover["t_mm"],
                                 np.asarray(cam_hover["K"]), np.asarray(cam_hover["dist"]))[0].reshape(-1, 2)
        full_mask = np.zeros((720, 1280), np.uint8)
        cv2.fillConvexPoly(full_mask, cv2.convexHull(proj.astype(np.float32)).astype(np.int32), 255)
        bx, by, bw, bh = cv2.boundingRect(full_mask)
        occluder = np.zeros((720, 1280), np.uint8)
        cv2.rectangle(occluder, (bx - 10, by + bh - 55), (bx + 45, by + bh + 10), 255, -1)
        occluded_mask = cv2.bitwise_and(full_mask, cv2.bitwise_not(occluder))
        fitted = fit_cube_pose_3d(
            occluded_mask, cam_hover, table_z, cube_edge_mm=40.0, valid_mask=cv2.bitwise_not(occluder),
        )
        np.testing.assert_allclose(fitted["center_xy_mm"], [true_cx, true_cy], atol=1.5)
        self.assertGreater(fitted["iou"], 0.92)

        # 3) 验证分辨率不匹配时跳过排除多边形，以及非法配置被拒绝。
        self.assertIsNone(color_exclusion_mask((480, 640), self.cfg["vision"]["blue"]))
        with self.assertRaisesRegex(ValueError, "exclude_image_size"):
            color_exclusion_mask((720, 1280), {"exclude_image_size": [1280], "exclude_polygons": [[[0, 0], [1, 0], [1, 1]]]})
        with self.assertRaisesRegex(ValueError, "exclude_polygons"):
            color_exclusion_mask((720, 1280), {"exclude_polygons": [[[0, 0], [1, 1]]]})

    def test_real_stage1_scene_plan_refine_and_verify(self):
        """使用现场实拍双框照片验证：动态检测 → 俯视轨迹规划 → 悬停精修 → 放后验收。"""
        obs_path = ROOT / "outputs/stage1-pick-place/00_observe.png"
        hover_path = ROOT / "outputs/stage1-pick-place/01_pick_hover.png"
        post_path = ROOT / "outputs/stage1-pick-place/10_post_observe.png"
        if not (obs_path.is_file() and hover_path.is_file() and post_path.is_file()):
            self.skipTest("缺少现场实拍回归样本")

        obs_frame = cv2.imread(str(obs_path))
        cam_obs = camera_at(self.cfg, self.obs_joints)
        self.cfg["geometry"]["camera"] = cam_obs
        bounds = joint_bounds(self.cfg)

        scene = detect_stage1_scene(obs_frame, self.cfg, cam_obs)
        self.assertGreater(scene["blue_cube_3d"]["iou"], 0.85)
        steps = make_plan(
            self.cfg, scene["centers"], obs_frame.shape[1::-1], bounds=bounds,
            cube_pose_3d=scene["blue_cube_3d"], target_frame_3d=scene["orange_frame_3d"],
        )
        self.assertEqual(len(steps), 11)
        # 所有路点第 5 轴均需保持在相机朝上的安全区间 [-150°, -25°] 内。
        for step in steps:
            self.assertGreaterEqual(step.joints[4], -150.0)
            self.assertLessEqual(step.joints[4], -25.0)

        # 验证悬停近景 3D 精修。
        hover_frame = cv2.imread(str(hover_path))
        refined = refine_stage1_pick(self.cfg, self.hover_joints, hover_frame, bounds=bounds)
        self.assertEqual(set(refined.keys()), {"cube_3d", "pick_pre", "pick_work", "pick_lift"})

        # 验证放后复检：放后图通过，抓前图（蓝块仍在粉色框内）不通过。
        post_frame = cv2.imread(str(post_path))
        verdict_after = verify_stage1_transfer(post_frame, self.cfg, cam_obs)
        self.assertTrue(verdict_after["passed"])
        self.assertEqual(verdict_after["blue_pixels_in_pink_frame"], 0)
        self.assertLess(verdict_after["placement_offset_mm"], 25.0)

        verdict_before = verify_stage1_transfer(obs_frame, self.cfg, cam_obs)
        self.assertFalse(verdict_before["passed"])

    def test_stage1_safety_guards_keep_arm_torque_and_no_twitch(self):
        """验证第一阶段安全保护：高位启停绝不卸除 F1–F5 力矩、F6 采用低力矩上限、开合爪期间零前馈跳变。"""
        from unittest.mock import Mock
        from kaola_arm.follower import _configure_stage1_keep_torque, _release_gripper_only, _check_servo_health
        from kaola_arm.planning import JOINTS, MOTORS

        # 1) 验证规划步方向一致性：闭爪/松爪与下探方向一致，返回观察位不加前馈。
        steps = make_plan(
            self.cfg, {"pink": (600, 170), "blue": (676, 194), "orange": (1105, 202)}, [1280, 720],
            cube_pose_3d={"center_xy_mm": [313.0, -6.5], "yaw_deg": 82.5},
            target_frame_3d={"center_xy_mm": [310.0, -157.0], "angle_deg": 79.3},
        )
        by_name = {s.name: s for s in steps}
        self.assertEqual(by_name["下探抓取深度"].direction, "down")
        self.assertEqual(by_name["闭爪夹紧蓝块"].direction, "down")
        self.assertEqual(by_name["轻放入橙色框内"].direction, "down")
        self.assertEqual(by_name["松爪释放蓝块"].direction, "down")
        self.assertEqual(by_name["返回观察位"].direction, "")

        # 2) 验证高位观察位已上电启动时，绝不调用 disable_torque，且给 F6 设置 220 低力矩上限。
        from test_pick_place import SimFollower
        robot = SimFollower()
        robot.state = np.r_[self.cfg["home_deg"], 45.45]
        regs = {"Operating_Mode": 0, "Torque_Enable": 1, "Status": 0, "Present_Temperature": 32, "Present_Load": 40}
        robot.bus.read.side_effect = lambda reg, motor, **kw: regs[reg]
        _configure_stage1_keep_torque(robot, lambda pose: None, self.cfg)
        robot.bus.disable_torque.assert_not_called()
        writes = [(c.args[0], c.args[1], c.args[2]) for c in robot.bus.write.call_args_list]
        self.assertIn(("Torque_Limit", "gripper", 220), writes)
        self.assertIn(("Torque_Enable", "gripper", 1), writes)

        # 3) 验证结束后只卸载夹爪 F6 并恢复 500 力矩上限，绝不给 F1–F5 卸力。
        robot.bus.reset_mock()
        _release_gripper_only(robot)
        robot.bus.disable_torque.assert_not_called()
        end_writes = [(c.args[0], c.args[1], c.args[2]) for c in robot.bus.write.call_args_list]
        self.assertEqual(end_writes, [("Torque_Enable", "gripper", 0), ("Torque_Limit", "gripper", 500)])

        # 4) 验证过温、故障与正/负向负载保护（重点回归：LeRobot 对 Present_Load 已做符号解码，
        # 负负载如 -40 不应因按位与绕回成 984 而误报；真正超限的正/负负载必须立刻中止）。
        from kaola_arm.follower import check_servo_health, load_magnitude
        import reset_so101

        self.assertEqual(load_magnitude(0), 0)
        self.assertEqual(load_magnitude(40), 40)
        self.assertEqual(load_magnitude(-1), 1)
        self.assertEqual(load_magnitude(-40), 40)
        self.assertEqual(load_magnitude(-600), 600)
        self.assertEqual(load_magnitude(1024), 0)
        self.assertEqual(load_magnitude(1064), 40)
        self.assertEqual(load_magnitude(1624), 600)

        # 轻微负负载（如本次实机 shoulder_pan = -40）与夹爪高负载都不应误报。
        def normal_signed_load(reg, motor, **kw):
            if reg == "Present_Load":
                return -700 if motor == "gripper" else -40
            return 32 if reg == "Present_Temperature" else 0

        robot.bus.read.side_effect = normal_signed_load
        check_servo_health(robot)
        reset_so101._check_health(robot, check_load=True)

        # 真实超限的负负载与正负载都必须触发堵转保护（且 reset_so101 check_load=False 时放行）。
        for bad_load in (-550, -620, 550, 620):
            robot.bus.read.side_effect = (
                lambda reg, motor, bl=bad_load, **kw: bl if (reg == "Present_Load" and motor == "shoulder_pan") else 0
            )
            with self.assertRaisesRegex(RuntimeError, "负载过高"):
                _check_servo_health(robot)
            with self.assertRaisesRegex(RuntimeError, "负载过高"):
                reset_so101._check_health(robot, check_load=True)
            reset_so101._check_health(robot, check_load=False)

        robot.bus.read.side_effect = lambda reg, motor, **kw: 60 if (reg == "Present_Temperature" and motor == "shoulder_lift") else 0
        with self.assertRaisesRegex(RuntimeError, "温度过高"):
            _check_servo_health(robot)
        robot.bus.read.side_effect = lambda reg, motor, **kw: 4 if (reg == "Status" and motor == "elbow_flex") else 0
        with self.assertRaisesRegex(RuntimeError, "硬件故障"):
            _check_servo_health(robot)

    def test_move_settles_with_home_static_droop_and_reports_worst_joint_on_timeout(self):
        """验证无前馈步（如起始张爪/返回观察位）在 ≤ 3.0° 静差停稳时正常通过，超限时报错并指出最差关节。"""
        from unittest.mock import patch
        from kaola_arm.follower import move
        from kaola_arm.planning import Step
        from test_pick_place import SimFollower

        home = np.asarray(self.cfg["home_deg"], dtype=float)
        bounds = joint_bounds(self.cfg)
        step = Step("起始张爪", home, self.cfg["grip_open"], direction="")

        # 1) 模拟 elbow_flex 存在 +2.5° 重力静差且保持不动（处于 check_home 允许的 3.0° 内）→ 应稳态到位。
        robot = SimFollower()
        drooped = np.r_[home + np.array([0.0, 0.0, 2.5, 0.0, 0.0]), self.cfg["grip_open"]]
        robot.state = drooped.copy()
        robot.bus.sync_write.side_effect = lambda reg, goals, **kw: None  # 模拟静摩擦拉不动

        with patch("kaola_arm.follower.time.sleep"):
            move(robot, step, self.cfg, False, bounds=bounds)

        # 2) 若静差达到 +3.6°（超过 3.0° 允许范围）→ 必须超时报错并指明 elbow_flex。
        stuck = SimFollower()
        stuck.state = np.r_[home + np.array([0.0, 0.0, 3.6, 0.0, 0.0]), self.cfg["grip_open"]]
        stuck.bus.sync_write.side_effect = lambda reg, goals, **kw: None

        ticks = iter(i * 0.5 for i in range(100))
        with patch("kaola_arm.follower.time.sleep"), patch("kaola_arm.follower.time.monotonic", side_effect=ticks):
            with self.assertRaisesRegex(RuntimeError, r"起始张爪 到位超时.*elbow_flex"):
                move(stuck, step, self.cfg, False, bounds=bounds)


if __name__ == "__main__":
    unittest.main()
