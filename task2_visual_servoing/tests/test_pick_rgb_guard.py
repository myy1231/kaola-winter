"""M2.1 启动定高后的单帧外置 RGB 移位和遮挡回归。"""
import unittest

import cv2
import numpy as np

from ..config.loader import load_config
from ..core.kinematics import SO101Kinematics
from ..perception.cube_model_rgbd import detect_blue_cube_from_rgb, project_cube_silhouette
from ..perception.gemini305_rgbd import PartialCubeObservation, build_workspace_roi_mask, guarded_shift_mm
from ..perception.wrist_tracker import WristBlueTracker
from ..scripts.test_task2_pbvs_sim_offline import BLUE, GeminiRenderer, observation


class PickRGBGuardTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cv2.setNumThreads(1)
        cfg = load_config()
        gem = cfg["gemini305"]
        cal = gem["calibration"]
        model = gem["offline_camera_models"]["848x530"]
        cls.K, cls.dist, cls.T = map(np.asarray, (model["K"], model["dist"], cal["T_base_ext"]))
        cls.roi = build_workspace_roi_mask((530, 848), cls.K, cls.dist, cls.T,
                                           cal["workspace_xy_mm"], (cal["table_z_mm"], gem["roi_top_mm"]))
        cls.hsv, cls.workspace = gem["blue_hsv"], cal["workspace_xy_mm"]
        cls.limit = cfg["state_machine"]["push_shift_mm"]
        cls.table = -1.036  # 19:33 启动窗口
        cls.xyz = np.array([318., 140.5, cls.table + 40.])

    def image(self, xyz, yaw=15.):
        poly, _ = project_cube_silhouette(xyz, yaw, self.K, self.dist, self.T)
        bgr = np.zeros((*self.roi.shape, 3), np.uint8)
        cv2.fillConvexPoly(bgr, np.rint(poly).astype(np.int32), (255, 0, 0))
        return bgr

    def detect(self, bgr, mask=None, *, report_partial=False):
        return detect_blue_cube_from_rgb(
            bgr, self.K, self.dist, self.T, self.roi, self.hsv, self.table,
            workspace_xy_mm=self.workspace, ignore_mask=mask, report_partial=report_partial)

    def test_same_center_yaw_sweep_at_three_recorded_arm_poses(self):
        # 只改变蓝块偏航，隔离理想轮廓下的角度影响。共用 FK 不检验实物机械误差。
        cfg = load_config()
        kin, camera = SO101Kinematics(cfg), GeminiRenderer(cfg)
        tracker = WristBlueTracker(cfg, kin, yolo_gate=False)
        top = camera.table_z + camera.edge
        green = observation([239., -27., top], 12.)
        for x, y, angles in (
            (280.774, 126.697, [-36.4396, -.9231, 18.5495, 54.2857, -87.8681]),
            (253.536, 147.301, [-44., -8.1319, 27.956, 52.4396, -79.8681]),
            (253.753, 78.879, [-29.1429, -23.5165, 44.5714, 51.3846, -70.022]),
        ):
            xyz, q = np.array([x, y, top]), np.asarray(angles)
            for yaw in range(0, 91, 15):
                with self.subTest(x=x, y=y, yaw=yaw):
                    rgb, _, _ = camera.render(green, observation(xyz, yaw))
                    ext = detect_blue_cube_from_rgb(rgb, camera.K, camera.dist, camera.T_base_ext,
                                                    camera.roi, self.hsv, camera.table_z,
                                                    workspace_xy_mm=self.workspace)
                    hull, _ = project_cube_silhouette(xyz, yaw, kin.K, kin.dist, kin.forward_camera(q))
                    image = np.full((*cfg["image_size"][::-1], 3), 38, np.uint8)
                    cv2.fillConvexPoly(image, np.rint(hull).astype(np.int32), BLUE)
                    tracker.reset()
                    wrist = tracker.observe(image, 1., q, np.zeros(5), top)
                    self.assertIsNotNone(ext)
                    self.assertIsNotNone(wrist)
                    self.assertFalse(wrist.partial_occlusion)
                    self.assertLess(np.linalg.norm(wrist.center_base_mm - ext.center_xyz_base_mm), .5)

    def test_partial_edge_observations_are_not_motion_estimates(self):
        errors = []
        for x, y in ((318., 140.5), (251., -20.), (285., 48.)):
            xyz = np.array([x, y, self.table + 40.])
            for yaw in range(0, 90, 15):
                full = self.image(xyz, yaw)
                a, b, w, h = cv2.boundingRect(full[:, :, 0])
                contour = cv2.findContours(full[:, :, 0], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0][0][:, 0]
                for u, v in ((.25, 0), (.75, 0), (1, .25), (1, .75), (.25, 1), (.75, 1), (0, .25), (0, .75)):
                    frame = full.copy()
                    center = contour[np.argmin(np.linalg.norm(contour - [a+w*u, b+h*v], axis=1))]
                    cv2.circle(frame, tuple(center), 12, (0, 0, 0), -1)
                    result = self.detect(frame, report_partial=True)
                    if isinstance(result, PartialCubeObservation):
                        self.assertIsNone(self.detect(frame))
                        self.assertLessEqual(result.edge_rmse_px, 2.)
                        errors.append(np.linalg.norm(result.center_xyz_base_mm - xyz))
        self.assertGreaterEqual(len(errors), 135)
        self.assertLess(max(errors), 1.)

    def test_partial_cannot_override_ambiguous_or_missing_support(self):
        frame = self.image(self.xyz, 0.)
        x, y, w, h = cv2.boundingRect(frame[:, :, 0])
        cv2.circle(frame, (x+w, y+h//3), 12, (0, 0, 0), -1)
        self.assertIsInstance(self.detect(frame, report_partial=True), PartialCubeObservation)
        other = self.image(np.array([318., -30., self.xyz[2]]))
        self.assertIsNone(self.detect(frame | other, report_partial=True))
        self.assertIsNone(self.detect(frame, np.full_like(self.roi, 255), report_partial=True))
        self.assertIsNone(self.detect(frame * 0, report_partial=True))
        frame[y:y+3*h//4, x:x+w] = 0
        self.assertIsNone(self.detect(frame, report_partial=True))

    def test_fixed_height_missing_depth_and_asymmetric_occlusion(self):
        bgr = self.image(self.xyz)
        anchor = self.detect(bgr)
        self.assertIsNone(anchor.valid_depth_ratio)
        self.assertEqual(anchor.top_z_base_mm, self.table + 40.)
        self.assertLess(abs(anchor.yaw_deg - 15.), 2.)
        self.assertLess(np.linalg.norm(anchor.center_xyz_base_mm - self.xyz), 1.)
        # 只遮住上部，单帧量化误差把实际 -X 8 mm 推移低估至约 7.33 mm。
        mask = np.zeros_like(self.roi)
        mask[:349] = 255
        static = self.detect(bgr, mask)
        moved = self.detect(self.image(self.xyz - [8., 0., 0.]), mask)
        self.assertLess(guarded_shift_mm(static, anchor.center_xyz_base_mm), self.limit)
        delta = np.linalg.norm(moved.center_xyz_base_mm - anchor.center_xyz_base_mm)
        self.assertLess(delta, self.limit)
        self.assertGreater(guarded_shift_mm(moved, anchor.center_xyz_base_mm), self.limit)
        self.assertIsNone(self.detect(bgr * 0, mask))

    def test_yaw_and_translation_under_changing_visibility(self):
        mask = np.zeros_like(self.roi)
        mask[382:] = 255
        for yaw in (0., 45., 75.):
            anchor = self.detect(self.image(self.xyz, yaw)).center_xyz_base_mm
            for distance in (8., 12.):
                for angle in np.deg2rad(np.arange(0., 360., 45.)):
                    xyz = self.xyz + distance * np.array([np.cos(angle), np.sin(angle), 0.])
                    moved = self.detect(self.image(xyz, yaw), mask)
                    if moved is not None:
                        self.assertGreater(guarded_shift_mm(moved, anchor), self.limit)

    def test_reject_unknown_ambiguous_or_invalid_support(self):
        bgr = self.image(self.xyz)
        self.assertIsNone(self.detect(bgr, np.full_like(self.roi, 255)))
        mask = np.zeros_like(self.roi)
        mask[:383] = 255
        self.assertIsNone(self.detect(bgr, mask))
        self.assertIsNone(self.detect(bgr | self.image(np.array([318., -30., self.xyz[2]]))))
        # 保留外轮廓但大块内部缺失，不能让填充后的轮廓冒充真实可见面积。
        bgr[348:385, 436:470] = 0
        self.assertIsNone(self.detect(bgr))
        self.assertIsNone(self.detect(self.image(np.array([440., 115., self.xyz[2]]))))
        with self.assertRaises(ValueError):
            self.detect(bgr, mask[:-1])

    def test_reject_non_cube_and_low_saturation(self):
        bgr = self.image(self.xyz)
        bgr[bgr[:, :, 0] != 0] = (255, 125, 125)
        self.assertIsNone(self.detect(bgr))
        cv2.rectangle(bgr, (420, 339), (490, 359), (255, 0, 0), -1)
        self.assertIsNone(self.detect(bgr))

    def test_blue_forearm_leak_touching_robot_mask_does_not_veto_cube(self):
        bgr = self.image(self.xyz)
        mask = np.zeros_like(self.roi)
        # 模拟下探时夹爪遮住蓝块上半部，且机器人遮罩右侧边缘漏出大面积细长蓝色前臂条带。
        mask[:352, 410:495] = 255
        mask[180:250, 485:508] = 255
        cv2.rectangle(bgr, (508, 185), (528, 245), (255, 0, 0), -1)  # 1200 px > 0.5 * 可见蓝块面积
        est = self.detect(bgr, mask)
        self.assertIsNotNone(est)
        self.assertLess(np.linalg.norm(est.center_xyz_base_mm - self.xyz), 1.5)
        # 远离机器人遮罩的同等面积未知蓝色物块仍须按歧义拒绝。
        unattached = self.image(self.xyz)
        cv2.rectangle(unattached, (508, 185), (528, 245), (255, 0, 0), -1)
        only_cube_occ = np.zeros_like(self.roi)
        only_cube_occ[:352, 410:495] = 255
        self.assertIsNone(self.detect(unattached, only_cube_occ))
        # 即使超过 6 个贴边小碎片，排在第 7 位的大面积独立未知蓝块也不可漏过歧义检查。
        many = self.image(self.xyz)
        many_mask = only_cube_occ.copy()
        for idx in range(6):
            y0 = 140 + idx * 32
            many_mask[y0:y0+24, 480:495] = 255
            cv2.rectangle(many, (495, y0), (535, y0+22), (255, 0, 0), -1)  # 贴边大碎片
        cv2.rectangle(many, (280, 220), (315, 250), (255, 0, 0), -1)  # 第 7+ 个独立未知蓝块 >= 50%
        self.assertIsNone(self.detect(many, many_mask))
