"""合成相机和 SO-101 模型的离线验证，无需串口、摄像头或学习策略。"""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from calibrate_camera import intrinsics
from kaola_arm.geometry import forward, geometry_poses, joint_bounds, load_camera, pixel_to_base, validate_path
from kaola_arm.planning import make_plan
from kaola_arm.wrist import camera_at

DATA = Path(__file__).resolve().parent / "data"


class GeometryTest(unittest.TestCase):
    def setUp(self):
        path = DATA / "geometry_demo.json"
        self.cfg = json.loads(path.read_text())
        load_camera(self.cfg, path)
        self.g = self.cfg["geometry"]
        self.cam = self.g["camera"] = camera_at(self.cfg,self.cfg["home_deg"])

    def project(self, xyz):
        uv, _ = cv2.projectPoints(np.asarray(xyz, dtype=float), np.array(self.cam["rvec"]),
                                  np.array(self.cam["t_mm"], float), np.asarray(self.cam["K"], float),
                                  np.array(self.cam["dist"]))
        return uv.reshape(-1, 2)

    def test_independent_points_and_heights(self):
        points = np.array([[150,-35,0],[240,-35,0],[240,35,0],[150,35,0],[198,6,0],[205,11,20]])
        rows = np.c_[self.project(points), points]
        for row in rows:
            np.testing.assert_allclose(pixel_to_base(row[:2],row[4],self.cam,[640,480]),row[2:],atol=1e-5)

    def test_ik_at_both_heights_with_motor_mapping(self):
        centers = dict(blue=[150,180], red=[460,280])
        sign = np.array([-1,1,-1,1,-1])
        offset = np.array([4,-3,2,1,0])
        self.g.update(model_sign=sign, model_zero_deg=offset, tcp_offset_mm=[1,-1,2])
        for phase in ("pick","place"):
            self.g[phase]["reference_deg"] = (np.array(self.g[phase]["reference_deg"]) - offset) * sign
        steps = make_plan(self.cfg, centers, [640,480])
        for phase, key, index in [("pick","blue",1), ("place","red",5)]:
            region = self.g[phase]
            goal = pixel_to_base(centers[key], region["plane_z_mm"], self.cam, [640,480])
            for i, height in enumerate(("hover_z_mm","work_z_mm")):
                pose = forward(steps[index+i].joints * sign + offset, self.g["tcp_offset_mm"])
                self.assertLess(np.linalg.norm(pose[:3,3] - [*goal[:2],region[height]]), 0.5)

    def test_unreachable_and_outside(self):
        with self.assertRaisesRegex(ValueError, "区域外"):
            geometry_poses(self.cfg, "pick", [0,240])
        self.g["pick"]["hover_z_mm"] = 2000
        with self.assertRaisesRegex(ValueError, "IK"):
            geometry_poses(self.cfg, "pick", [320,240])

    def test_joint_limits_include_model_mapping_and_eeprom_margin(self):
        self.cfg.update(joint_min_deg=[-200] * 5, joint_max_deg=[200] * 5, joint_margin_deg=3)
        self.g["model_sign"][0] = -1
        self.g["model_zero_deg"][0] = 12
        low, high = joint_bounds(self.cfg, ([-150, -80, -150, -150, -150], [150, 70, 150, 150, 150]))
        np.testing.assert_allclose(low[:2], [-95, -77], atol=0.05)
        np.testing.assert_allclose(high[:2], [119, 67], atol=0.05)
        self.cfg["joint_margin_deg"] = 75
        with self.assertRaisesRegex(ValueError, "shoulder_lift"):
            joint_bounds(self.cfg, ([-150, -80, -150, -150, -150], [150, 70, 150, 150, 150]))

    def test_path_rejects_table_crossing_between_clear_endpoints(self):
        start = [0, 10, 20, 85, 0]
        end = [0, 40, 20, -60, 0]
        validate_path(self.cfg, start, start)
        validate_path(self.cfg, end, end)
        with self.assertRaisesRegex(ValueError, "插值.*桌面") as caught:
            validate_path(self.cfg, start, end)
        self.assertNotIn("插值 0.0%", str(caught.exception))
        self.assertNotIn("插值 100.0%", str(caught.exception))

    def test_work_height_and_wrist_roll_consistency(self):
        self.g.update(table_z_mm=44, table_clearance_mm=1)
        with self.assertRaisesRegex(ValueError, "工作高度.*桌面"):
            geometry_poses(self.cfg, "pick", [150, 180])
        self.g["table_z_mm"] = 0
        self.g["pick"]["reference_deg"][4] = 10
        with self.assertRaisesRegex(ValueError, "wrist_roll"):
            geometry_poses(self.cfg, "pick", [150, 180])

    def test_path_checks_calibrated_wrist_camera_position(self):
        q = self.cfg["home_deg"]
        tool = forward(q, np.zeros(3))
        camera = np.eye(4)
        camera[:3, 3] = tool[:3, :3].T @ (np.array([180, 10, -4]) - tool[:3, 3])
        self.cam["tool_from_camera"] = camera
        with self.assertRaisesRegex(ValueError, "相机光心.*桌面"):
            validate_path(self.cfg, q, q)

    def test_reject_camera_below_table(self):
        self.cam.update(rvec=[0.,0.,0.], t_mm=[-200.,0.,500.])
        with self.assertRaisesRegex(ValueError, "光心"):
            pixel_to_base([320,240], 0, self.cam, [640,480])

    @patch("calibrate_camera.cv2.findChessboardCornersSB")
    @patch("calibrate_camera.cv2.imread")
    def test_repeated_board_with_subpixel_noise(self, read, corners):
        read.return_value = np.zeros((480,640), np.uint8)
        pts = np.float32(np.indices((5,7)).T.reshape(-1,1,2) * 20 + 100)
        corners.side_effect = [(True,pts), (True,pts+0.25), (True,pts[::-1]-0.3)]
        with self.assertRaisesRegex(ValueError, "三张"):
            intrinsics(["1","2","3"], (7,5), 20)

    def test_chessboard_fit(self):
        # 同一个平面棋盘的多视角投影，检测的是渲染后的实际图片角点。
        K = np.array([[600.,0,320],[0,600.,240],[0,0,1]])
        tile = 44
        board = np.kron((np.indices((6,8)).sum(axis=0) % 2).astype(np.uint8), np.ones((tile,tile),np.uint8))*255
        world = np.float32([[0,0,0],[160,0,0],[160,120,0],[0,120,0]])
        source = np.float32([[0,0],[352,0],[352,264],[0,264]])
        with TemporaryDirectory() as tmp:
            paths = []
            for i, angles in enumerate(((.1,.2,0),(-.3,.1,.1),(.25,-.3,0),(-.2,.4,-.1),(.1,-.35,.15))):
                dest = cv2.projectPoints(world,np.array(angles),np.array([-78.,-60.,370.+i*9]),K,None)[0]
                H = cv2.getPerspectiveTransform(source, dest.reshape(4,2))
                image = cv2.warpPerspective(board,H,(640,480),borderValue=180)
                path = Path(tmp)/f"{i}.png"
                cv2.imwrite(str(path),image)
                paths.append(path)
            camera = intrinsics(paths,(7,5),20)
            self.assertLess(camera["rms_px"],0.5)
            self.assertAlmostEqual(camera["K"][0][0],600,delta=35)
