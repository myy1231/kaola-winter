import unittest

try:
    import mujoco
except ImportError as error:
    raise unittest.SkipTest("需要 MuJoCo 环境") from error
import numpy as np

from check_trajectory import SCENE, check_trajectory


class TrajectoryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = mujoco.MjModel.from_xml_path(str(SCENE))

    def check_segment(self, start, end):
        jaw_min, jaw_max = self.model.joint("gripper").range
        opening = (np.deg2rad(25) - jaw_min) / (jaw_max - jaw_min) * 100
        return check_trajectory(self.model, ["起点", "终点"], np.deg2rad([start, end]),
                                np.full(2, opening))

    def test_observe_and_small_pan_are_clear(self):
        self.assertGreaterEqual(self.check_segment([12, -70, 40, 75, -90],
                                                   [13, -70, 40, 75, -90]), 2)

    def test_collision_between_clear_endpoints(self):
        first = [39, 12, 33, 0, -90]
        last = [26, 33, -20, 64, -90]
        self.check_segment(first, first)
        self.check_segment(last, last)
        with self.assertRaisesRegex(ValueError, "target_wall_y_neg"):
            self.check_segment(first, last)

    def test_collision_with_pink_source_frame(self):
        first = [-39, 12, 33, 0, -90]
        last = [-26, 33, -20, 64, -90]
        self.check_segment(first, first)
        self.check_segment(last, last)
        with self.assertRaisesRegex(ValueError, "source_wall_y_pos"):
            self.check_segment(first, last)

    def test_source_and_target_frames_match_cad_dimensions(self):
        table = self.model.geom("table")
        table_top_z = table.pos[2] + table.size[2]
        for body_name, prefix, expected_mat in (
            ("source_frame", "source", "pink_frame"),
            ("target_frame", "target", "orange_frame"),
        ):
            body = self.model.body(body_name)
            mat_id = self.model.material(expected_mat).id
            walls = {
                side: self.model.geom(f"{prefix}_wall_{side}")
                for side in ("y_pos", "y_neg", "x_neg", "x_pos")
            }
            for geom in walls.values():
                self.assertEqual(int(geom.bodyid[0]), body.id)
                self.assertEqual(int(geom.matid[0]), mat_id)
                self.assertAlmostEqual(geom.size[2] * 2, 0.010, places=6)
                self.assertAlmostEqual(body.pos[2] + geom.pos[2] - geom.size[2], table_top_z, places=6)
            # Outer 120x120 mm, inner opening 100x100 mm, wall width 10 mm
            outer_x = (walls["x_pos"].pos[0] + walls["x_pos"].size[0]) - (walls["x_neg"].pos[0] - walls["x_neg"].size[0])
            outer_y = (walls["y_pos"].pos[1] + walls["y_pos"].size[1]) - (walls["y_neg"].pos[1] - walls["y_neg"].size[1])
            inner_x = (walls["x_pos"].pos[0] - walls["x_pos"].size[0]) - (walls["x_neg"].pos[0] + walls["x_neg"].size[0])
            inner_y = (walls["y_pos"].pos[1] - walls["y_pos"].size[1]) - (walls["y_neg"].pos[1] + walls["y_neg"].size[1])
            self.assertAlmostEqual(outer_x, 0.120, places=6)
            self.assertAlmostEqual(outer_y, 0.120, places=6)
            self.assertAlmostEqual(inner_x, 0.100, places=6)
            self.assertAlmostEqual(inner_y, 0.100, places=6)

        # Blue cube sits centered inside pink source_frame on the tabletop
        source_xy = self.model.body("source_frame").pos[:2]
        data = mujoco.MjData(self.model)
        mujoco.mj_resetDataKeyframe(self.model, data, self.model.key("observe").id)
        mujoco.mj_forward(self.model, data)
        cube_pos = data.body("blue_cube").xpos
        np.testing.assert_allclose(cube_pos[:2], source_xy, atol=1e-6)
        self.assertAlmostEqual(cube_pos[2] - self.model.geom("blue_cube_geom").size[2], table_top_z, places=6)
