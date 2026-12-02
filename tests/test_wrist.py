"""腕部相机的坐标链、手眼求解和观察姿态回归测试。"""

import json
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from calibrate_wrist import board, chessboard_corners, chessboard_points, fit_handeye
from kaola_arm.feedback import align
from kaola_arm.geometry import pixel_to_base, poses_at_xy
from kaola_arm.wrist import camera_at, plane_map, stationary, tool_pose


class WristTest(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads((Path(__file__).parent/"data/geometry_demo.json").read_text())
        self.cfg.update(camera_mount="wrist", view_tolerance_deg=.4)
        self.g = self.cfg["geometry"]
        self.q = np.array([0., -20, 30, 65, 0])
        tool = tool_pose(self.g, self.q)
        base_camera = np.eye(4)
        base_camera[:3,:3] = cv2.Rodrigues(np.array([3.0, .04, 0.]))[0]
        base_camera[:3,3] = [190, 0, 260]
        self.X = np.linalg.inv(tool) @ base_camera
        self.g["camera"] = dict(K=[[430.,0,320],[0,430.,240],[0,0,1]],dist=[-.08,.01,0.,0.,0.],
                                image_size=[640,480],tool_from_camera=self.X.tolist(),
                                workspace_xy_mm=[[120,-70],[280,-70],[280,70],[120,70]])
        self.g["camera"] = camera_at(self.cfg, self.q)

    def test_handeye(self):
        base_board = np.eye(4)
        base_board[:3,3] = [170, -40, 5]
        pairs = []
        for delta in ([0,0,0,0,0],[20,0,0,0,0],[0,8,6,0,0],[0,0,0,0,25],[12,3,-5,6,-17]):
            arm = tool_pose(self.g, self.q + delta)
            pairs.append((arm, np.linalg.inv(arm @ self.X) @ base_board))
        corners = board(12).getChessboardCorners()
        np.testing.assert_allclose(fit_handeye(pairs[:4], pairs[4:], corners,.01),self.X,atol=1e-7)
        pairs[-1][1][0,3] += 10
        with self.assertRaisesRegex(ValueError, "超限"):
            fit_handeye(pairs[:4], pairs[4:], corners,.5)
        with self.assertRaisesRegex(ValueError, "姿态"):
            fit_handeye([pairs[0]]*4, pairs[4:], corners,1)

    def test_chessboard_corner_order_after_camera_roll(self):
        # 原点对应黑色外角内侧的交点，各个转角下都必须还原出相同的物理点。
        cell, edge = 40, 60
        image = np.full((6 * cell + 2 * edge, 9 * cell + 2 * edge), 255, np.uint8)
        for row in range(6):
            for col in range(9):
                if (row + col) % 2 == 0:
                    y, x = edge + row * cell, edge + col * cell
                    image[y:y+cell, x:x+cell] = 0
        points = chessboard_points(25)
        expected = points[:, :2] * cell / 25 + edge + cell - .5
        np.testing.assert_allclose(chessboard_corners(image)[:, 0], expected, atol=.4)
        for angle in (90, 180, 270):
            with self.subTest(angle=angle):
                expected = np.column_stack((expected[:, 1], image.shape[1] - 1 - expected[:, 0]))
                image = np.rot90(image).copy()
                np.testing.assert_allclose(chessboard_corners(image)[:, 0], expected, atol=.4)

    def test_reprojection_after_roll(self):
        ref = self.g["camera"]
        current = camera_at(self.cfg, self.q + [5,0,0,0,12])
        uv = [330,200]
        point = pixel_to_base(uv, 20, ref, ref["image_size"])
        pixel = plane_map(ref,current,20)[uv[1],uv[0]]
        self.assertGreater(np.linalg.norm(pixel-uv), 5)
        np.testing.assert_allclose(pixel_to_base(pixel,20,current,[640,480]),point,atol=.001)
        with self.assertRaisesRegex(ValueError,"变化"):
            stationary(self.q, self.q + 1, self.cfg)

    def test_hover_without_marker(self):
        # 在实测悬停姿态渲染蓝块轮廓，通过实际分割与跨视角映射完成对准。
        center = np.array([190.,0.])
        q = poses_at_xy(self.cfg,"pick",center)[0]
        base_cam = np.eye(4)
        base_cam[:3,:3] = np.diag([1.,-1.,-1.])
        base_cam[:3,3] = [190.,0.,260.]
        self.g["camera"]["tool_from_camera"] = (np.linalg.inv(tool_pose(self.g,q)) @ base_cam).tolist()
        ref = self.g["camera"] = camera_at(self.cfg, q + [2,0,0,0,0])
        cam = camera_at(self.cfg,q)
        def project(points, c):
            return cv2.projectPoints(np.array(points,float),c["rvec"],c["t_mm"],
                                     np.array(c["K"]),np.array(c["dist"]))[0].reshape(-1,2)
        corners = [[x,y,20] for x,y in [(180,-10),(200,-10),(200,10),(180,10)]]
        poly = project(corners,cam)
        frame = np.zeros((480,640,3),np.uint8)
        cv2.fillConvexPoly(frame,np.rint(poly).astype(np.int32),(255,0,0))
        initial = project([[190,0,20]],ref)[0]
        move = Mock()
        with patch("kaola_arm.feedback.stable_measurement", side_effect=lambda cfg,fn,cam: (fn(frame),frame)):
            align(self.cfg,"pick",initial,70,False,move,joints=lambda:q)
        move.assert_not_called()

    def test_wrist_photo_plan_entry(self):
        from contextlib import redirect_stdout
        import io
        from run_pick_place import main
        root = Path(__file__).resolve().parents[1]
        argv = ["pick", "--config", str(root/"tests/data/geometry_demo.json"), "plan",
                "--image", str(root/"samples/demo.png"), "--joints", *(["0"]*5)]
        output = io.StringIO()
        with patch("sys.argv", argv), redirect_stdout(output):
            main()
        self.assertIn("返回起点", output.getvalue())
