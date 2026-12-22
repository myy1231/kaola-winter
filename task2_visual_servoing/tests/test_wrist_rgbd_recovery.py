"""M2.1 腕部证据不足时的 Gemini 补充识别和缓降保护。"""

from dataclasses import replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import cv2
import numpy as np

from task2_visual_servoing.config.loader import CONFIG_DIR, load_config
from task2_visual_servoing.control.ibvs_controller import StackedIBVSController
from task2_visual_servoing.control.m21_state_machine import ActionType, M21StateMachine, State
from task2_visual_servoing.core.kinematics import SO101Kinematics
from task2_visual_servoing.perception.gemini305_rgbd import ExternalCubeEstimate
from task2_visual_servoing.perception.wrist_tracker import WristBlueTracker, wrap_angle_90
from task2_visual_servoing.scripts.test_ibvs_sim_offline import render_top


class WristRecoveryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cv2.setNumThreads(1)
        cls.cfg = load_config()
        cls.kin = SO101Kinematics(cls.cfg)
        # 003119 第四次缓降的关节反馈，其余均为合成数据。
        cls.q = np.array([-40.92, 7.34, 6.24, 58.15, -107.21])
        cls.dq = np.zeros(5)
        cls.point = np.r_[cls.kin.forward_tcp(cls.q)[:2, 3], 35.741]
        cls.ext = ExternalCubeEstimate(cls.point, cls.point[2], 1200, .9, .95, (1, 1, 40, 40), .985)

    def setUp(self):
        self.tracker = WristBlueTracker(self.cfg, self.kin, yolo_gate=lambda _: [])

    @staticmethod
    def _render_cube_3d(kin, q_deg, point, size, *, yaw_deg=0.0, edge_mm=40.0, ruler=False):
        cam = kin.forward_camera(q_deg)
        a = np.deg2rad(yaw_deg)
        Rz = np.array([[np.cos(a), -np.sin(a), 0.], [np.sin(a), np.cos(a), 0.], [0., 0., 1.]])
        corners = np.array([
            [-.5, -.5, 0.], [.5, -.5, 0.], [.5, .5, 0.], [-.5, .5, 0.],
            [-.5, -.5, -1.], [.5, -.5, -1.], [.5, .5, -1.], [-.5, .5, -1.],
        ])
        edges = ((0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7))
        t = np.linspace(0, 1, 9, endpoint=False)[:, None, None]
        e0 = corners[[i for i, _ in edges]]
        e1 = corners[[j for _, j in edges]]
        xyz = np.asarray(point) + ((e0[None] + t * (e1 - e0)[None]).reshape(-1, 3) * edge_mm) @ Rz.T
        pc = (xyz - cam[:3, 3]) @ cam[:3, :3]
        img = np.full((size[1], size[0], 3), 38, dtype=np.uint8)
        if np.any(pc[:, 2] <= 0):
            return img
        uv = cv2.projectPoints(pc, np.zeros(3), np.zeros(3), kin.K, kin.dist)[0][:, 0]
        hull = cv2.convexHull(uv.astype(np.float32)).reshape(-1, 2)
        cv2.fillConvexPoly(img, np.rint(hull).astype(np.int32), (220, 63, 18))
        if ruler:
            y0, y1 = float(np.min(hull[:, 1])), float(np.max(hull[:, 1]))
            cv2.rectangle(img, (0, round(y0)), (size[0], round(y0 + 0.36 * (y1 - y0))), (118, 118, 118), cv2.FILLED)
        return img

    def image(self, point, yaw=15., *, ruler=False):
        img = self._render_cube_3d(self.kin, self.q, point, self.cfg["image_size"], yaw_deg=yaw, ruler=ruler)
        mask = (img[:, :, 0] > 180).astype(np.uint8) * 255
        img[self.tracker.allowed == 0] = (220, 63, 18)
        return img, mask

    def observe(self, img, ext, stamp=1.):
        return self.tracker.observe(img, stamp, self.q, self.dq, self.point[2], external=ext)

    def test_gripper_sweep_preserves_primary_and_restores_center(self):
        primary = recovered = 0
        for x in (0, -6, -12, -16, -18):
            for y in (11, 15, 19, 23, 27, 31):
                point = self.point + [x, y, 0.]
                ext = replace(self.ext, center_xyz_base_mm=point + [3., 4., 0.])
                for yaw in range(0, 90, 15):
                    with self.subTest(x=x, y=y, yaw=yaw):
                        img, mask = self.image(point, yaw)
                        self.tracker.yolo_gate = lambda _: [(.95, mask)]
                        self.tracker.reset()
                        raw = self.observe(img, None)
                        self.tracker.reset()
                        obs = self.observe(img, ext)
                        self.assertIsNotNone(obs)
                        self.assertTrue(obs.orientation_valid)
                        if raw is not None and raw.orientation_valid:
                            primary += 1
                            self.assertEqual(obs.gate_source, "yolo")
                            np.testing.assert_array_equal(obs.center_base_mm, raw.center_base_mm)
                        else:
                            recovered += 1
                            self.assertEqual(obs.gate_source, "gemini_rgbd")
                            self.assertGreater(obs.visible_iou, .95)
                            self.assertLess(np.linalg.norm(obs.center_base_mm - point), .25)
                            self.assertLess(abs(wrap_angle_90(obs.base_yaw_deg - yaw)), .5)
        self.assertGreater(primary, 0)
        self.assertGreater(recovered, 100)

    def test_recorded_wrist_images_with_yolo_misses(self):
        # 每帧独立模拟一次漏检，Gemini 使用采集前测得的固定位置。
        # 12-19 历史实录相对当前多源重标外参存在约 20.3–22.5 mm 采集前先验偏置：
        # ① 生产默认 20.0 mm 门限必须严格拒收超限先验帧（保护线上防误锁）；
        # ② 仅在该 12-19 历史夹具内放宽至 25.0 mm 以验证全部 12 张实拍图的 gemini_rgbd 恢复能力。
        folder = Path(__file__).resolve().parents[2] / "outputs/task2-yolo-seg-eval/session-20261219-190436"
        if not (folder / "manifest.json").is_file():
            self.skipTest("Wrist capture missing")
        manifest = json.loads((folder / "manifest.json").read_text())
        point = np.array(manifest["blue_cube_gemini"]["center_xyz_base_mm"])
        ext = replace(self.ext, center_xyz_base_mm=point, top_z_base_mm=point[2])

        # 生产默认 20 mm 门限回归：显式确认超限的 12-19 历史先验帧被安全拒绝，未被静默放宽。
        self.assertEqual(self.cfg["wrist_tracker"]["rgbd_recovery"]["max_center_delta_mm"], 20.0)
        sample_05 = next(s for s in manifest["samples"] if s["index"] == 5)
        self.tracker.reset()
        self.assertIsNone(self.tracker.observe(
            cv2.imread(str(folder / sample_05["image"])), 1., np.array(sample_05["actual_q_deg"]),
            self.dq, point[2], external=ext,
        ))

        cfg_hist = json.loads(json.dumps(self.cfg))
        cfg_hist["wrist_tracker"]["rgbd_recovery"]["max_center_delta_mm"] = 25.0
        hist_tracker = WristBlueTracker(cfg_hist, self.kin, yolo_gate=lambda _: [])
        for sample in manifest["samples"]:
            with self.subTest(name=sample["name"]):
                hist_tracker.reset()
                image = cv2.imread(str(folder / sample["image"]))
                obs = hist_tracker.observe(image, 1., np.array(sample["actual_q_deg"]), self.dq,
                                           point[2], external=ext)
                if sample["index"] in (2, 3, 4):
                    self.assertIsNone(obs)  # 仅蓝夹指、底座或画面边缘半块。
                elif sample["index"] >= 5:
                    self.assertIsNotNone(obs)
                    self.assertEqual(obs.gate_source, "gemini_rgbd")
                    if sample["index"] in (8, 21):
                        self.assertTrue(obs.touches_gripper)
                        self.assertLess(obs.rectified_area_ratio, .94)

    def test_static_gripper_occlusion_with_noisy_gemini_and_missing_yolo(self):
        point = self.point + [-18., 26., 0.]
        img, _ = self.image(point, 45.)
        fingers = cv2.dilate(255 - self.tracker.allowed, np.ones((5, 5), np.uint8))
        img[fingers > 0] = (220, 63, 18)
        for i, offset in enumerate(([15., 11., 0.], [12., 10., 0.], [13., 11., 0.])):
            stamp = 1. + i * .05
            ext = replace(self.ext, center_xyz_base_mm=point + offset, timestamp_s=stamp - .075)
            obs = self.observe(img, ext, stamp)
            self.assertIsNotNone(obs)
            self.assertTrue(obs.touches_gripper)
            self.assertLess(np.linalg.norm(obs.center_base_mm - point), .5)
            if i:
                self.assertTrue(obs.velocity_valid)
                self.assertLess(obs.target_speed_mm_s, .1)
        # 补检得到的位置不能在两路都缺证据时自行延续。
        self.assertIsNone(self.observe(img, None, 1.15))

    def test_missing_yolo_uses_rgbd_position_without_copying_its_noise(self):
        img, _ = self.image(self.point)
        obs = self.observe(img, replace(self.ext, center_xyz_base_mm=self.point + [8., 4., 0.]))
        self.assertFalse(obs.velocity_valid)
        self.assertEqual(obs.primary_failure, "gate_miss")
        again = self.observe(img, replace(self.ext, center_xyz_base_mm=self.point - [8., 4., 0.],
                                          timestamp_s=1.04), 1.05)
        self.assertTrue(again.velocity_valid)
        self.assertLess(again.target_speed_mm_s, .1)
        self.assertLess(np.linalg.norm(again.center_base_mm - self.point), .15)
        moved, _ = self.image(self.point + [0., 4., 0.])
        pushed = self.observe(moved, replace(self.ext, timestamp_s=1.09), 1.10)
        self.assertGreater(pushed.target_speed_mm_s, 70.)
        machine = self.descent()
        self.assertIn("wrist speed", machine._descent_fault(self.q, pushed, self.ext))

    def test_table_rgb_recovery_needs_this_round_height_orientation_and_freshness(self):
        img, _ = self.image(self.point)
        rgb = replace(self.ext, valid_depth_ratio=None, yaw_deg=15., shift_margin_mm=1.4)
        self.assertEqual(self.observe(img, rgb).gate_source, "gemini_rgb")
        for stale in (replace(rgb, timestamp_s=.6), replace(rgb, yaw_deg=None),
                      replace(rgb, top_z_base_mm=self.point[2]+.1), replace(rgb, shift_margin_mm=0.)):
            self.tracker.reset()
            self.assertIsNone(self.observe(img, stale))

    def test_recovery_rejects_wrong_target_unexplained_occlusion_and_stale_depth(self):
        img, mask = self.image(self.point)
        for ext in (None, replace(self.ext, timestamp_s=None), replace(self.ext, timestamp_s=.80),
                    replace(self.ext, top_z_base_mm=self.point[2]+12.), replace(self.ext, confidence=.2),
                    replace(self.ext, valid_depth_ratio=.1),
                    replace(self.ext, center_xyz_base_mm=self.point + [22., 0., 0.])):
            self.tracker.reset()
            self.assertIsNone(self.observe(img, ext))
        fingers = np.zeros_like(img)
        fingers[self.tracker.allowed == 0] = (220, 63, 18)
        for wrong in (fingers, self.image(self.point, ruler=True)[0]):
            self.tracker.reset()
            self.assertIsNone(self.observe(wrong, self.ext))
        # 腕部主检测成功时，Gemini 偏差不能抹掉这次识别。
        self.tracker.reset()
        self.tracker.yolo_gate = lambda _: [(.95, mask)]
        self.assertEqual(self.observe(img, replace(self.ext, timestamp_s=.5)).gate_source, "yolo")

    def descent(self):
        machine = M21StateMachine(self.cfg, self.kin, StackedIBVSController(self.cfg, self.kin))
        machine.state = State.IBVS_DESCENT
        machine.z_top_mm = self.point[2]
        machine._descent_z = self.kin.forward_tcp(self.q)[2, 3]
        machine._descent_anchor = self.point[:2]
        machine._descent_external = self.point
        machine._last_descent_velocity_s = 1.
        return machine

    def test_gemini_alone_can_only_hold_until_wrist_recovers(self):
        for lost in ("timeout", "push", "both", "recover"):
            with self.subTest(lost=lost):
                machine = self.descent()
                initial_z = machine._descent_z
                held = machine.step(1.06, self.q, self.dq, None, replace(self.ext, timestamp_s=1.04))
                self.assertEqual(held.kind, ActionType.HOLD)
                self.assertEqual(machine.state, State.IBVS_DESCENT)
                self.assertEqual(machine._descent_z, initial_z)
                if lost == "recover":
                    img, _ = self.image(self.point)
                    for t, expected in ((1.12, ActionType.HOLD), (1.18, ActionType.STREAM_JOINTS)):
                        ext = replace(self.ext, timestamp_s=t)
                        obs = self.observe(img, ext, t)
                        self.assertEqual(machine.step(t, self.q, self.dq, obs, ext).kind, expected)
                    continue
                t = 1.26 if lost == "timeout" else 1.12
                ext = replace(self.ext, timestamp_s=t)
                if lost == "push":
                    ext = replace(ext, center_xyz_base_mm=self.point + [8., 0., 0.])
                action = machine.step(t, self.q, self.dq, None, None if lost == "both" else ext)
                self.assertEqual(action.reason, "Descent retreat")
                self.assertEqual(machine.state, State.IBVS_TRACK)

    def test_legacy_defaults_and_invalid_thresholds(self):
        raw = json.loads((CONFIG_DIR / "task2.json").read_text())
        recovery = raw["wrist_tracker"].pop("rgbd_recovery")
        with TemporaryDirectory() as tmp:
            file = Path(tmp) / "task2.json"
            file.write_text(json.dumps(raw))
            self.assertEqual(load_config(file)["wrist_tracker"]["rgbd_recovery"], recovery)
            for key in recovery:
                raw["wrist_tracker"]["rgbd_recovery"] = {**recovery, key: 0}
                file.write_text(json.dumps(raw))
                with self.assertRaisesRegex(ValueError, key):
                    load_config(file)
