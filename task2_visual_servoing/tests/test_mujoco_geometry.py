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

    def test_board_matches_separate_roll_sweeps_and_low_open_pose(self):
        from task2_visual_servoing.scripts.check_wrist_housing import measure

        sessions = measure(self.cfg)
        self.assertEqual(sorted(s["poses"] for s in sessions.values()), [1, 6, 6])
        for sample in sessions.values():
            errors = sample["rmse_px"]
            self.assertLess(errors["model"], 5.)
            for other in ("optical", "front", "back_32"):
                self.assertLess(errors["model"], errors[other])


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


@unittest.skipUnless(HAS_MUJOCO, "optional MuJoCo")
class ReplayTest(unittest.TestCase):
    def test_wrist_board_blocks_gemini_but_not_its_own_camera(self):
        from task2_visual_servoing.sim.scene import Layout, load_scene
        from task2_visual_servoing.sim.visibility import first_hits

        cfg = load_config()
        kin = SO101Kinematics(cfg)
        model, data = load_scene(cfg, kin, "848x530", Layout())
        # 默认下探末点。直接与 PCB 盒体求交，独立核对整机射线的首交点。
        q = np.array([-35.231, 4.098, 25.013, 67.935, -108.942])
        set_arm(model, data, kin, q, cfg["grip_open"])
        mj.mj_forward(model, data)
        pcb = data.geom("wrist_camera_pcb")
        origin = data.cam("gemini305").xpos
        ray = pcb.xpos - origin
        ray /= np.linalg.norm(ray)
        expected = mj.mju_rayGeom(pcb.xpos, pcb.xmat, model.geom(pcb.id).size,
                                  origin, ray, mj.mjtGeom.mjGEOM_BOX)
        groups = [0, 0, 1, 0, 0, 0]
        ids, distances = first_hits(model, data, origin, [ray, -ray], groups)
        self.assertGreater(expected, .25)
        self.assertEqual(ids.tolist(), [pcb.id, -1])
        self.assertAlmostEqual(distances[0], expected, places=10)
        self.assertEqual(distances[1], -1.)
        excluded, _ = first_hits(model, data, origin, [ray], groups, exclude=model.body("wrist_camera_module").id)
        self.assertNotEqual(excluded[0], pcb.id)

    def test_planned_replay_detects_occlusion_and_missing_finger(self):
        from task2_visual_servoing.scripts.check_mujoco_trajectory import replay
        from task2_visual_servoing.sim.scene import Layout

        result = replay(load_config(), Layout(), "848x530", stride=10)
        self.assertIsNone(result["first_forbidden"])
        self.assertGreater(result["samples"], 1000)
        self.assertEqual(result["first_missing_bilateral"]["phase"], "lift")
        self.assertEqual(result["bilateral_samples"], 0)
        self.assertGreater(result["peak_contacts"]["moving_finger"]["depth_mm"], 5.)
        for sample in result["grip_sweep"]:
            self.assertGreater(sample["gap_mm"]["fixed_finger"], 0.)
            self.assertLess(sample["gap_mm"]["moving_finger"], -5.)
        ends = result["phase_ends"]
        np.testing.assert_allclose(ends["return_home"]["motor_deg"], load_config()["home_deg"])
        self.assertIn("return_home", ends)
        self.assertGreater(ends["pick_hover"]["gemini305"]["blue"]["fraction"], .9)
        self.assertLess(ends["plunge"]["gemini305"]["blue"]["fraction"], .8)
        self.assertGreater(ends["plunge"]["gemini305"]["fk_roi"]["masked_blue"], 0)
        self.assertLess(ends["stack_hover"]["wrist_cam"]["green"]["fraction"], .5)
        self.assertGreater(ends["stack_hover"]["gemini305"]["green"]["fraction"], .9)
        for row in ends.values():
            for name in ("wrist_cam", "gemini305"):
                for color in ("blue", "green"):
                    self.assertLessEqual(row[name][color]["visible"], row[name][color]["in_frame"])

    def test_initial_overlap_is_reported_at_home(self):
        from unittest.mock import patch
        from task2_visual_servoing.scripts import check_mujoco_trajectory as check
        from task2_visual_servoing.sim.scene import HISTORICAL, planar_pose
        from task2_visual_servoing.sim.trajectory import Sample

        cfg = load_config()
        pose = planar_pose(HISTORICAL.blue, cfg["geometry"]["table_z_mm"] + 20)
        start = Sample("home", np.asarray(cfg["home_deg"]), cfg["grip_open"], pose)
        with patch.object(check, "planned_samples", return_value=[start]):
            report = check.replay(cfg, HISTORICAL, "848x530", stride=10)
        self.assertEqual(report["first_forbidden"]["index"], 0)
        self.assertIn("target_wall_x_neg", report["first_forbidden"]["geoms"])

    def test_contact_rules_are_phase_specific(self):
        from task2_visual_servoing.scripts.check_mujoco_trajectory import contact_kind
        from task2_visual_servoing.sim.scene import Layout, load_scene

        cfg = load_config()
        model, _ = load_scene(cfg, SO101Kinematics(cfg), "848x530", Layout())

        def classify(other, phase):
            return contact_kind(model, [model.geom("blue_cube_geom").id, model.geom(other).id], phase)

        self.assertEqual(classify("moving_jaw_box3", "close"), "moving_finger")
        self.assertEqual(classify("moving_jaw_box3", "retreat"), "forbidden")
        self.assertEqual(classify("fixed_jaw_box3", "plunge"), "forbidden")
        self.assertEqual(classify("target_wall_x_neg", "open"), "forbidden")
        self.assertEqual(classify("green_cube_geom", "open"), "stack")
        self.assertEqual(classify("green_cube_geom", "transit"), "forbidden")
        self.assertEqual(classify("table", "transit"), "forbidden")


@unittest.skipUnless(HAS_MUJOCO, "optional MuJoCo")
class JawCalibrationTest(unittest.TestCase):
    def test_tick_fit_and_rejection(self):
        from task2_visual_servoing.scripts.fit_mujoco_jaw import fit_tick_angle

        ticks = np.array([1811., 1835., 1954., 2054., 2146.])
        angles = 21. + .088*(ticks-1800)
        np.testing.assert_allclose(fit_tick_angle(ticks, angles), [.088, 21.])
        with self.assertRaises(ValueError):
            fit_tick_angle(ticks, -angles)
        with self.assertRaises(ValueError):
            fit_tick_angle(ticks[:3], angles[:3])

    def test_recorded_return_stroke(self):
        from pathlib import Path
        from task2_visual_servoing.scripts.fit_mujoco_jaw import analyze

        folder = Path(__file__).resolve().parents[2] / "outputs/task2-sim-jaw/session-20261220-0300"
        if not folder.is_dir():
            self.skipTest("Local jaw capture missing")
        result = analyze(folder)
        self.assertEqual(len(result["rows"]), 12)
        self.assertGreater(result["return_predicted_mean_iou"], result["return_nominal_mean_iou"] + .3)
        self.assertLess(result["return_angle_mae_deg"], .5)
        self.assertEqual(len(result["probe"]), 2)
        # 两档夹爪开度跨过名义接触点，分别检查残余穿透和正间隙。
        self.assertLess(result["probe"][0]["candidate_mm"]["moving_finger"], 0.)
        self.assertGreater(result["probe"][1]["candidate_mm"]["moving_finger"], 0.)
        for item in result["probe"]:
            self.assertLess(item["nominal_mm"]["moving_finger"], -5.)
            self.assertLess(abs(item["candidate_mm"]["moving_finger"]), 1.)
            self.assertAlmostEqual(item["candidate_mm"]["fixed_finger"], item["nominal_mm"]["fixed_finger"])

    def test_inconsistent_zero_rechecks_and_restores_cube(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        from task2_visual_servoing.scripts.check_mujoco_trajectory import _cube_distance_mm

        data = SimpleNamespace(geom_xpos=np.array([[.2, .1, .03]]))
        saved = data.geom_xpos.copy()

        def distance(model, state, cube, finger, limit, points):
            points[:] = [0, 0, 0, .015, 0, 0]
            if np.array_equal(state.geom_xpos, saved):
                return 0.
            return .015

        with patch.object(mj, "mj_geomDistance", side_effect=distance):
            self.assertAlmostEqual(_cube_distance_mm(None, data, 0, 1), 15.)
        np.testing.assert_array_equal(data.geom_xpos, saved)

        def inconsistent(*args):
            distance(*args)
            return 0.

        with patch.object(mj, "mj_geomDistance", side_effect=inconsistent):
            with self.assertRaises(ValueError):
                _cube_distance_mm(None, data, 0, 1)
        np.testing.assert_array_equal(data.geom_xpos, saved)

    def test_loaded_feedback_bounds_and_pose_invariance(self):
        from task2_visual_servoing.scripts.check_loaded_jaw import jaw_angles, place_cube
        from task2_visual_servoing.sim.scene import Layout, load_scene

        fit = dict(train_tick_bounds=[1811, 2146], slope_deg_per_tick=.088, angle_at_1800_deg=20.82,
                   rows=[dict(tick=1811, nominal_deg=15.), dict(tick=2146, nominal_deg=40.)])
        self.assertAlmostEqual(jaw_angles(fit, 1813)[1], 21.964)
        for tick in (1804, 2147, np.nan):
            with self.assertRaises(ValueError):
                jaw_angles(fit, tick)

        cfg = load_config()
        kin = SO101Kinematics(cfg)
        model, data = load_scene(cfg, kin, "1280x800", Layout())
        # 固定指最近球面在工具 X = -0.55 mm。40 mm 方块右面在 -6 mm。
        for roll in np.linspace(-145, -45, 21):
            q = np.array(cfg["home_deg"])
            q[4] = roll
            set_arm(model, data, kin, q, 0.)
            tool = kin.forward_tool(q)
            center = tool[:3, 3] + tool[:3, :3] @ [-26., 0., 0.]
            result = place_cube(model, data, center, tool[:3, :3], 22.)
            self.assertAlmostEqual(result["fixed_finger"], 5.45, places=3)
            self.assertLess(result["moving_finger"], -3.)
