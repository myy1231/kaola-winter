"""只用内存中的 MJPG 和假管线复核抓取与叠放切流，绝不打开设备。"""

from dataclasses import replace
from types import SimpleNamespace
import time
import unittest
from unittest.mock import MagicMock, Mock, patch

import cv2
import numpy as np

from ..config.loader import load_config
from ..perception import cube_model_rgbd, gemini305_rgbd as camera


class PickStreamTests(unittest.TestCase):
    def setUp(self):
        self.stream = camera.Gemini305Stream(load_config())
        self.stream.cfg = dict(self.stream.cfg, ae_warmup_s=0., startup_plane_frames=2)
        self.image = np.full((self.stream.height, self.stream.width, 3), 100, np.uint8)
        self.depth = np.full(self.image.shape[:2], 600., np.float32)
        self.report = SimpleNamespace(passed=True, offset_error_mm=-1.2)

    def fake_start(self):
        stream = self.stream
        ob = MagicMock()
        devices = ob.Context.return_value.query_devices.return_value
        devices.get_count.return_value = 1
        device = devices.get_device_by_index.return_value
        device.get_device_info.return_value.get_name.return_value = "Gemini 305"
        device.get_current_preset_name.return_value = "Default"
        device.get_bool_property.return_value = True
        ob.AlignFilter.return_value.get_config_value.side_effect = [1., 1., 0.] * 2
        pipelines = [MagicMock() for _ in range(3)]
        ob.Pipeline.side_effect = pipelines
        self.enterContext(patch.object(camera, "_load_sdk", return_value=ob))
        self.enterContext(patch.object(camera, "Thread")).return_value.is_alive.return_value = False
        self.enterContext(patch.object(stream, "_camera_model"))
        self.enterContext(patch.object(stream, "_configure_filters"))
        self.enterContext(patch.object(stream, "_check_startup_plane",
                                      side_effect=lambda *_a, **_kw: setattr(stream, "plane_report", self.report)))
        self.addCleanup(stream.close)
        with patch.object(stream, "_read_frame",
                          side_effect=lambda: (self.image, self.depth if stream._rgb_table_z_mm is None else None,
                                               time.monotonic())):
            stream.start(pick_rgb=True)
        return pipelines

    def test_rgb_only_between_two_synchronized_streams(self):
        first, rgb, stack = self.fake_start()
        stream = self.stream
        self.assertAlmostEqual(stream._rgb_table_z_mm, -1.2)
        self.assertIsNone(stream.get_latest_frame())
        self.assertEqual(first.get_stream_profile_list.call_count, 2)
        first.stop.assert_called_once()
        self.assertEqual(rgb.get_stream_profile_list.call_count, 1)
        rgb.disable_frame_sync.assert_called_once()
        rgb.enable_frame_sync.assert_not_called()
        stamp = time.monotonic()
        poll = Mock()
        with patch.object(stream, "_read_frame", side_effect=[None, (self.image, self.depth, stamp)]):
            self.assertEqual(stream.resume_rgbd(poll), stamp)
        self.assertGreaterEqual(poll.call_count, 3)
        rgb.stop.assert_called_once()
        stack.enable_frame_sync.assert_called_once()
        self.assertEqual(stack.get_stream_profile_list.call_count, 2)
        self.assertIs(stream.get_latest_frame()[1], self.depth)
        self.assertIs(stream.plane_report, self.report)

    def test_no_rgb_on_bad_table_and_no_stack_on_handoff_failure(self):
        with self.assertRaisesRegex(ValueError, "bare-table"):
            self.stream.start(pick_rgb=True, skip_plane_check=True)
        self.report.passed = False
        with self.assertRaisesRegex(RuntimeError, "passing bare-table"):
            self.fake_start()
        self.assertIsNone(self.stream.pipeline)

    def test_handoff_rejects_stale_frame_or_lost_load(self):
        for lost in (False, True):
            with self.subTest(lost=lost):
                self.fake_start()
                poll = Mock(side_effect=RuntimeError("lost load") if lost else None)
                with (patch.object(self.stream, "_read_frame", return_value=(self.image, self.depth, 0.)),
                      self.assertRaisesRegex(RuntimeError, "lost load" if lost else "expired")):
                    self.stream.resume_rgbd(poll)
                self.assertIsNone(self.stream.pipeline)
                self.assertIsNone(self.stream.get_latest_frame())

    def test_color_does_not_query_depth_or_renew_duplicate_frames(self):
        stream = self.stream
        stream._rgb_table_z_mm = -1.2
        stream.pipeline = Mock()
        frames = stream.pipeline.wait_for_frames.return_value
        color = frames.get_color_frame.return_value
        color.get_timestamp_us.side_effect = [10, 10, 20, 21, 22]
        color.get_data.side_effect = [cv2.imencode(".jpg", img)[1] for img in
                                      (self.image, self.image, self.image[:20], self.image + 10)]
        bgr, depth, _ = stream._read_frame()
        self.assertIsNone(depth)
        np.testing.assert_array_equal(bgr, self.image)
        for _ in range(3):
            self.assertIsNone(stream._read_frame())
        self.assertIsNotNone(stream._read_frame())
        frames.get_color_frame.return_value = None
        self.assertIsNone(stream._read_frame())
        frames.get_depth_frame.assert_not_called()

    def test_queued_frame_keeps_its_age_when_capture_resumes(self):
        stream = self.stream
        stream._rgb_table_z_mm = -1.2
        stream.pipeline = Mock()
        color = stream.pipeline.wait_for_frames.return_value.get_color_frame.return_value
        color.get_timestamp_us.side_effect = [1000000, 1033000, float("nan"), 1240000, 1400000]
        color.get_data.side_effect = [cv2.imencode(".jpg", self.image+i)[1] for i in (0, 5, 10)]
        with patch.object(camera.time, "monotonic", side_effect=[10., 10.35, 10.36, 10.37, 10.4]):
            self.assertAlmostEqual(stream._read_frame()[2], 10.)
            self.assertIsNone(stream._read_frame())
            self.assertIsNone(stream._read_frame())
            self.assertAlmostEqual(stream._read_frame()[2], 10.24)
            self.assertAlmostEqual(stream._read_frame()[2], 10.4)

    def test_missing_image_or_robot_mask_cannot_reuse_target(self):
        stream = self.stream
        stream._rgb_table_z_mm = -1.2
        stream.K = stream.dist = stream.roi = None
        stream.enable_robot_exclusion(Mock())
        mask = np.zeros(self.image.shape[:2], np.uint8)
        cube = camera.ExternalCubeEstimate(np.array([200., 40., 38.8]), 38.8, 800, None, .9, (0, 0, 40, 40),
                                           yaw_deg=12., shift_margin_mm=1.4)
        frame = self.image, None, time.monotonic()
        stream.update_robot_pose(frame[2], np.zeros(5))

        def capture(result, ready=True, estimate=cube):
            def read():
                stream._stop.set()
                return result

            stream._stop.clear()
            with (patch.object(stream, "_read_frame", side_effect=read),
                  patch.object(stream, "_robot_exclusion_mask", return_value=(ready, mask if ready else None)),
                  patch.object(cube_model_rgbd, "detect_blue_cube_from_rgb", return_value=estimate) as detector,
                  patch.object(camera, "detect_blue_cube_from_rgbd", side_effect=AssertionError("queried depth"))):
                stream._capture()
                if result is not None and ready:
                    self.assertIs(detector.call_args.kwargs["ignore_mask"], mask)
                else:
                    detector.assert_not_called()
            return stream.get_latest_detection()

        for invalid in ((None,), (frame, False), (frame, True, None)):
            target, detection = capture(frame)
            self.assertIsNone(detection.depth_mm)
            self.assertIsNone(target.valid_depth_ratio)
            self.assertEqual(target.timestamp_s, frame[2])
            self.assertIsNone(capture(*invalid)[0])
        stream._latest = replace(cube, timestamp_s=frame[2]-1.)
        self.assertIsNone(stream.get_latest_cube())
        self.assertIsNone(stream.get_latest_frame())
