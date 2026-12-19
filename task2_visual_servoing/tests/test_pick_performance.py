"""离线检查 M2.1 加速前后的视觉语义和健康巡检。"""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from ..config.loader import load_config
from ..core.kinematics import MOTORS, SO101Kinematics
from ..core.servo_bus import SO101ServoBus
from ..perception import wrist_tracker
from ..scripts import run_task2_pick_stack as runner


class PerformanceTest(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config()
        self.kin = SO101Kinematics(self.cfg)

    def test_local_dilation_matches_full_image(self):
        tracker = wrist_tracker.WristBlueTracker(self.cfg, self.kin, yolo_gate=lambda _: [])
        size = (tracker.height, tracker.width)
        for x, y in [(0, 0), (1, 100), (1240, 710), (111, 211), (1279, 0)]:
            a, b = np.zeros(size, np.uint8), np.zeros(size, np.uint8)
            a[y:y+18, x:x+25] = 1
            b[y:y+12, x:x+30] = 55
            expected = cv2.dilate(np.where(a | b, 255, 0).astype(np.uint8), tracker._yolo_dilate_kernel)
            result, ok, fallback = tracker._semantic_gate_mask([(.9, a), (.8, b)], None)
            self.assertTrue(ok and not fallback)
            np.testing.assert_array_equal(result, expected)

    def test_graph_warmup_fallback_and_live_error(self):
        # 这里只替换 GPU 前向和原预测器，不要求安装 CUDA。
        gate = wrist_tracker.YoloBlueGate.__new__(wrist_tracker.YoloBlueGate)
        gate.model = Mock()
        gate.cfg = {"cuda_graph": True}
        gate.device, gate.imgsz, gate.conf, gate.class_id, gate.half = "cuda:0", 640, .45, 0, False
        image = np.zeros((8, 8, 3), np.uint8)
        empty = SimpleNamespace(masks=None)
        gate.model.predict.return_value = [empty]
        with patch.object(wrist_tracker, "_GraphInference", side_effect=RuntimeError("unsupported")):
            with self.assertWarnsRegex(RuntimeWarning, "unsupported"):
                gate.warmup(image)
        self.assertFalse(gate.graph_active)
        self.assertEqual(gate(image), [])
        graph = Mock(side_effect=[empty, RuntimeError("replay failed")])
        with patch.object(wrist_tracker, "_GraphInference", return_value=graph):
            gate.warmup(image)
        self.assertTrue(gate.graph_active)
        with self.assertRaisesRegex(RuntimeError, "replay failed"):
            gate(image)

    def test_group_health_rereads_same_motor_and_fails_closed(self):
        arm = SO101ServoBus(self.cfg, self.kin, sync_health=True)
        bus = Mock()
        arm.robot = SimpleNamespace(bus=bus)
        values = {"Status": 0, "Present_Temperature": 28, "Present_Load": 40}
        for reg, bad in (("Status", 4), ("Present_Temperature", 55), ("Present_Load", -550)):
            with self.subTest(register=reg):
                bus.reset_mock()
                groups = {k: dict.fromkeys(MOTORS, v) for k, v in values.items()}
                groups[reg]["wrist_roll"] = bad
                groups["Present_Load"]["gripper"] = 700
                bus.sync_read.side_effect = lambda name, normalize: groups[name]
                bus.read.return_value = values[reg]
                arm.check_servo_health()
                self.assertEqual(bus.sync_read.call_count, 3)
                bus.read.assert_called_once_with(reg, "wrist_roll", normalize=False)
                bus.read.return_value = bad
                with self.assertRaisesRegex(RuntimeError, "wrist_roll"):
                    arm.check_servo_health()
        bus.sync_read.side_effect = lambda name, normalize: {"wrist_roll": 0}
        with self.assertRaisesRegex(RuntimeError, "Incomplete"):
            arm.check_servo_health()
        bus.sync_read.side_effect = TimeoutError()
        with self.assertRaises(TimeoutError):
            arm.check_servo_health()

    def test_lazy_overlay_renders_only_for_output(self):
        args = runner._arguments(["--pick-only"])
        live = runner._LiveArm(Mock(), self.kin.bounds, args)
        render = Mock(return_value=np.zeros((8, 8, 3), np.uint8))
        live.overlay(render, "test")
        render.assert_not_called()
        args.show = True
        with patch.object(cv2, "imshow") as show:
            live.overlay(render, "test")
            show.assert_called_once_with("test", render.return_value)
        render.assert_called_once()
