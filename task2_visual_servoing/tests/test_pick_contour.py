"""18:49 静止目标缓降的 Gemini 轮廓、移位和可见路径回归。"""
from functools import partial
import unittest

import cv2
import numpy as np

from ..config.loader import load_config
from ..core.kinematics import SO101Kinematics
from ..perception.cube_model_rgbd import pick_target_visible
from ..perception.gemini305_rgbd import detect_blue_cube_from_rgbd, project_robot_exclusion_mask
from ..scripts.run_task2_pick_stack import _pick_machine
from ..scripts.test_task2_pbvs_sim_offline import GeminiRenderer, observation


class PickContourTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cv2.setNumThreads(1)
        cls.cfg = load_config()
        cls.kin = SO101Kinematics(cls.cfg)
        cls.cam = GeminiRenderer(cls.cfg)
        # 真实关节角配合同摆位估计的方块位姿。图像和深度由离线渲染器生成。
        cls.q277 = np.array([-34.5934, 24.5714, -24.7912, 73.8022, -113.4505])
        cls.q339 = np.array([-34.5934, 25.0989, -28.3077, 76.6154, -113.4505])
        cls.xyz = np.array([317.5, 140.2, 37.6])
        cls.yaw = 2.

    def mask(self, q):
        c = self.cam
        return project_robot_exclusion_mask(c.roi.shape, c.K, c.dist, c.T_base_ext,
                                            self.kin, q, dilate_px=4, open_gripper=True)

    def detect(self, rgb, depth, mask, *, contour=True):
        c = self.cam
        return detect_blue_cube_from_rgbd(
            rgb, depth, c.K, c.dist, c.T_base_ext, c.roi, self.cfg["gemini305"]["blue_hsv"],
            c.table_z, ignore_mask=mask, max_top_z_mm=115., max_footprint_mm=85.,
            workspace_xy_mm=self.cfg["geometry"]["workspace_xy_mm"], fit_contour=contour)

    def test_near_corner_depth_hole_uses_current_contour(self):
        bgr, depth, _ = self.cam.render(None, observation(self.xyz, self.yaw), noise=False)
        depth[:, 463:] = 0.
        for q in (self.q277, self.q339):
            mask = self.mask(q)
            self.assertIsNone(self.detect(bgr, depth, mask, contour=False))
            est = self.detect(bgr, depth, mask)
            self.assertIsNotNone(est)
            self.assertLess(np.linalg.norm(est.center_xyz_base_mm - self.xyz), .5)
            self.assertGreater(est.confidence, .35)
            self.assertIsNone(self.detect(bgr, depth * 0, mask))
            self.assertIsNone(self.detect(bgr * 0, depth, mask))
            self.assertIsNone(self.detect(bgr, depth, np.full_like(mask, 255)))
            mask[:, :468] = 255
            self.assertIsNone(self.detect(bgr, depth, mask))

    def test_visible_path_stays_on_roll_branch_and_rejects_push(self):
        c = self.cam
        machine = _pick_machine(self.cfg, self.kin, self.kin.bounds, False)
        q = self.kin.topdown_ik(np.array([316., 136., 62.6]), 25., self.yaw, seed=self.q277)
        bgr, depth, _ = c.render(None, observation(self.xyz, self.yaw), noise=False)
        anchor = self.detect(bgr, depth, self.mask(self.q277))
        machine._descent_external = anchor.center_xyz_base_mm
        machine.plunge_visible = partial(pick_target_visible, kin=self.kin, K=c.K, dist=c.dist,
                                         T=c.T_base_ext, roi=c.roi, edge_mm=40., dilate_px=4)
        path = machine._plan_plunge(self.kin.forward_tcp(q)[:3, 3], 19.6, q, self.yaw)
        self.assertEqual(machine.last_grasp_tilt_deg, 25.)
        self.assertLess(max(abs(np.diff(np.vstack([q, *path, *machine._lift_path])[:, 4]))), 2.)
        limit = machine.cfg["push_shift_mm"]
        for pose in (self.q339, q, *path):
            mask = self.mask(pose)
            static = self.detect(bgr, depth, mask)
            self.assertIsNotNone(static)
            self.assertGreaterEqual(static.confidence, machine.cfg["min_external_confidence"])
            self.assertLess(np.linalg.norm(static.center_xyz_base_mm - machine._descent_external), 1.)
            for angle in np.arange(0., 360., 45.):
                rad = np.deg2rad(angle)
                moved = self.xyz + 8. * np.array([np.cos(rad), np.sin(rad), 0.])
                img, z, _ = c.render(None, observation(moved, self.yaw), noise=False)
                est = self.detect(img, z, mask)
                if est is not None:
                    self.assertGreater(np.linalg.norm(est.center_xyz_base_mm - machine._descent_external), limit)
