"""可选的离线几何回归，未安装 MuJoCo 时不影响实机环境。"""

import importlib.util
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core.kinematics import SO101Kinematics

HAS_MUJOCO = importlib.util.find_spec("mujoco") is not None
if HAS_MUJOCO:
    import mujoco as mj

    from task2_visual_servoing.scripts.check_mujoco_alignment import check_alignment
    from task2_visual_servoing.sim.geometry import aligned_follower, camera_pose, lenses, set_arm


@unittest.skipUnless(HAS_MUJOCO, "optional MuJoCo")
class AlignmentTest(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config()
        self.kin = SO101Kinematics(self.cfg)

    def test_production_fk_projection_and_nominal_controls(self):
        for profile in ("848x530", "1280x800"):
            with self.subTest(profile=profile):
                result = check_alignment(self.cfg, [self.cfg["home_deg"], [14, -28, 32, 78, -65]], profile)
                self.assertTrue(result["passed"], result)
                self.assertGreater(result["raw_motor_median_mm"], 10.)
                self.assertGreater(result["nominal_wrist_median_px"], 10.)
                self.assertAlmostEqual(result["nominal_wrist_mm_deg"][0], 19.21, places=2)

    def test_wrist_rigid_on_roll_not_jaw(self):
        root = aligned_follower(self.cfg, self.kin, "848x530")
        model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        data = mj.MjData(model)
        q = np.array(self.cfg["home_deg"])
        poses = []
        for roll, opening in ((0, 45.45), (0, 21.83), (20, 21.83)):
            set_arm(model, data, self.kin, q + [0, 0, 0, 0, roll], opening)
            mj.mj_forward(model, data)
            poses.append(camera_pose(data, "wrist_cam"))
            np.testing.assert_allclose(camera_pose(data, "gemini305"),
                                       self.cfg["gemini305"]["calibration"]["T_base_ext"], atol=1e-9)
        np.testing.assert_allclose(poses[0], poses[1], atol=1e-10)
        self.assertGreater(np.linalg.norm(poses[2][:3, 3] - poses[1][:3, 3]), 10.)
        self.assertAlmostEqual(model.cam("wrist_cam").fovy[0], 52.398, places=3)
        for opening in (-1, 101, np.nan):
            with self.assertRaises(ValueError):
                set_arm(model, data, self.kin, q, opening)

    def test_principal_point_and_negative_depth(self):
        for lens in lenses(self.cfg, "848x530").values():
            uv = lens.project(np.array([[0., 0., 1.], [0., 0., -1.]]), np.eye(4))
            np.testing.assert_allclose(uv[0], lens.K[:2, 2])
            self.assertTrue(np.isnan(uv[1]).all())


@unittest.skipUnless(HAS_MUJOCO, "optional MuJoCo")
class SceneTest(unittest.TestCase):
    def test_export_and_load(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from task2_visual_servoing.scripts.check_mujoco_scene import inspect_scene
        from task2_visual_servoing.sim.scene import Layout

        cfg = load_config()
        with TemporaryDirectory() as folder:
            for profile in ("848x530", "1280x800"):
                path = Path(folder) / f"{profile}.xml"
                result = inspect_scene(cfg, Layout(), profile, path)
                self.assertTrue(result["passed"], result)
                model = mj.MjModel.from_xml_path(str(path))
                data = mj.MjData(model)
                mj.mj_resetDataKeyframe(model, data, model.key("home").id)
                mj.mj_step(model, data)
                self.assertAlmostEqual(data.time, .005)
                self.assertTrue(np.isfinite(data.qpos).all())
                self.assertEqual(model.nq, 20)
                self.assertAlmostEqual(data.joint("gripper").qpos[0], np.radians(40.), delta=.01)

    def test_riser_and_historical_wall_intersection(self):
        from task2_visual_servoing.scripts.check_mujoco_scene import inspect_scene
        from task2_visual_servoing.sim.scene import HISTORICAL, Layout, load_scene

        cfg = load_config()
        model, data = load_scene(cfg, SO101Kinematics(cfg), "848x530", Layout(riser_mm=20))
        self.assertAlmostEqual(data.body("blue_cube").xpos[2], .0376)
        self.assertAlmostEqual(data.body("green_cube").xpos[2], .0176)
        np.testing.assert_allclose(model.geom("green_cube_geom").size, .020)
        result = inspect_scene(cfg, HISTORICAL, "848x530")
        self.assertFalse(result["passed"])
        self.assertIn("target_wall_x_neg", result["overlaps"][0]["geoms"])
