"""合成蓝块与红框图像，验证遮挡、压线和连续帧核验。"""

import json
from pathlib import Path
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from kaola_arm.wrist import camera_at
from kaola_arm.geometry import load_camera
from kaola_arm.feedback import empty_reference, fully_inside, registered_center, verify_live
from kaola_vision.hsv_segmentation import segment_colors


def scene(blue=(150, 180), outline=True):
    frame = np.full((480, 640, 3), 190, np.uint8)
    if outline:
        cv2.rectangle(frame, (405, 225), (515, 335), (0, 0, 255), 7)
    x, y = blue
    cv2.rectangle(frame, (x-18, y-18), (x+18, y+18), (255, 0, 0), -1)
    return frame


class FeedbackTest(unittest.TestCase):
    def setUp(self):
        root = Path(__file__).resolve().parents[1]
        self.cfg = json.loads((root / "tests/data/geometry_demo.json").read_text())
        self.cfg["camera"] = "/dev/demo"
        load_camera(self.cfg, root / "tests/data/geometry_demo.json")
        self.footprint = (camera_at(self.cfg, self.cfg["home_deg"]), 20., 0.)
        self.ref = empty_reference(scene())
        self.settings = self.cfg["visual_feedback"]

    def test_hover_with_arm_across_frame(self):
        frame = scene()
        frame[219:251,425:481] = 190
        center = registered_center(segment_colors(frame)["red"], self.ref)
        np.testing.assert_allclose(center, [460,280], atol=1)
        frame[200:360,390:530] = 190
        with self.assertRaises(ValueError):
            registered_center(segment_colors(frame)["red"], self.ref)

    def test_inside_and_overpainted_border(self):
        for pos, expected in [((460, 280), True), ((424, 280), False), ((150, 180), False)]:
            with self.subTest(pos=pos):
                self.assertEqual(fully_inside(scene(pos), self.ref, self.settings, footprint=self.footprint), expected)
        with self.assertRaises(ValueError):
            fully_inside(scene(outline=False), self.ref, self.settings, footprint=self.footprint)
        broken = scene((460, 280))
        broken[220:235, 454:465] = 190
        with self.assertRaises(ValueError):
            fully_inside(broken, self.ref, self.settings, footprint=self.footprint)

    @patch("kaola_arm.perception.cv2.VideoCapture")
    def test_live_verdict(self, open_camera):
        cam = open_camera.return_value
        cam.read.return_value = (True, scene((460, 280)))
        verify_live(self.cfg, self.ref, footprint=self.footprint)
        self.assertEqual(cam.read.call_count, 5)
        cam.read.reset_mock()
        cam.read.return_value = (True, scene((405, 280)))
        with self.assertRaisesRegex(ValueError, "放置未通过"):
            verify_live(self.cfg, self.ref, footprint=self.footprint)
        self.assertEqual(cam.read.call_count, 5)

